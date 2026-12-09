"""Publish the zip tie geometry in the G1 pelvis frame."""

import mujoco as mj
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from zip_tie import HEAD, TIP, quaternion


class ZipTiePublisher(Node):
    def __init__(self, tie, context, fixed_frame='pelvis'):
        super().__init__('g1_zip_tie', context=context)
        self.tie = tie
        self.segment_names = tie.segment_names
        self.fixed_frame = fixed_frame
        self.tf_buffer = None
        self.last_stamp = None
        if fixed_frame != 'pelvis':
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
        self.markers = self.create_publisher(MarkerArray, '/g1/brida/markers', 10)
        self.head_pose = self.create_publisher(PoseStamped, '/g1/brida/head_pose', 10)
        self.tip_pose = self.create_publisher(PoseStamped, '/g1/brida/tip_pose', 10)
        self.assist = self.create_publisher(
            String, '/g1/brida/assist',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.last_assist_state = None

    def publish_geometry(self, model, data):
        if not rclpy.ok(context=self.context):
            return
        assist_state = self.tie.assist_state(data)
        if assist_state != self.last_assist_state:
            left, right = ('true' if engaged else 'false' for engaged in assist_state)
            self.assist.publish(String(data=f'left={left} right={right}'))
            self.last_assist_state = assist_state
        if self.tf_buffer is None:
            stamp = self.get_clock().now().to_msg()
        else:
            # The live simulator and joint-state publisher run asynchronously.
            # Use an available TF sample instead of requesting a future one.
            try:
                stamp = self.tf_buffer.lookup_transform(
                    self.fixed_frame, 'pelvis', Time()).header.stamp
            except TransformException:
                return
            # A static path returns zero and can serve every geometry sample.
            if stamp.sec or stamp.nanosec:
                if stamp == self.last_stamp:
                    return
                self.last_stamp = stamp
        mj.mj_kinematics(model, data)
        pelvis = data.body('pelvis')
        world_to_pelvis = pelvis.xmat.reshape(3, 3).T

        def point(position):
            x, y, z = (world_to_pelvis @ (position - pelvis.xpos)).tolist()
            return Point(x=x, y=y, z=z)

        def pose(site_name):
            site = data.site(site_name)
            result = PoseStamped()
            result.header.frame_id = 'pelvis'
            result.header.stamp = stamp
            result.pose.position = point(site.xpos)
            orientation = quaternion(world_to_pelvis @ site.xmat.reshape(3, 3)).tolist()
            (result.pose.orientation.w, result.pose.orientation.x,
             result.pose.orientation.y, result.pose.orientation.z) = orientation
            return result

        head, tip = pose(HEAD), pose(TIP)
        self.head_pose.publish(head)
        self.tip_pose.publish(tip)
        box = Marker(header=head.header, ns='brida', id=0, type=Marker.CUBE, pose=head.pose,
                     frame_locked=True)
        box.scale.x, box.scale.y, box.scale.z = 0.025, 0.035, 0.025
        box.color.r, box.color.a = 1.0, 1.0
        strip = Marker(header=head.header, ns='brida', id=1, type=Marker.LINE_STRIP,
                       frame_locked=True)
        strip.pose.orientation.w = 1.0
        strip.scale.x = 0.008
        strip.color.r = strip.color.g = strip.color.b = strip.color.a = 1.0
        strip.points = [point(data.body(name).xpos) for name in self.segment_names]
        strip.points.append(tip.pose.position)
        self.markers.publish(MarkerArray(markers=[box, strip]))
