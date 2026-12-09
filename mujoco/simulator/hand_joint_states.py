"""Publish the simulated Dex3 joint positions for robot_state_publisher."""

from rclpy.node import Node
from sensor_msgs.msg import JointState

from standing_pose import HAND_JOINT_NAMES


class HandJointStatePublisher(Node):
    def __init__(self, model, context):
        super().__init__('g1_hand_joint_states', context=context)
        self.addresses = [model.joint(name).qposadr[0] for name in HAND_JOINT_NAMES]
        self.publisher = self.create_publisher(JointState, '/joint_states', 10)

    def publish_positions(self, data):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(HAND_JOINT_NAMES)
        message.position = data.qpos[self.addresses].tolist()
        self.publisher.publish(message)
