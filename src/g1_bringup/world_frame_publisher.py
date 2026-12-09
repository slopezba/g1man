#!/usr/bin/env python3
"""Publish world -> root so the anchor frame coincides with world."""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener


def inverse_transform(transform):
    """Return the inverse rigid transform, preserving its timestamp."""
    qx, qy, qz, qw = (
        transform.transform.rotation.x,
        transform.transform.rotation.y,
        transform.transform.rotation.z,
        transform.transform.rotation.w,
    )
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError('looked-up transform has an invalid quaternion')
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm

    result = TransformStamped()
    result.header.stamp = transform.header.stamp
    result.header.frame_id = transform.child_frame_id
    result.child_frame_id = transform.header.frame_id
    result.transform.rotation.x = -qx
    result.transform.rotation.y = -qy
    result.transform.rotation.z = -qz
    result.transform.rotation.w = qw

    tx = transform.transform.translation.x
    ty = transform.transform.translation.y
    tz = transform.transform.translation.z
    # Apply the inverse rotation to the negated translation.
    result.transform.translation.x = -(
        (1 - 2 * (qy * qy + qz * qz)) * tx
        + 2 * (qx * qy - qz * qw) * ty
        + 2 * (qx * qz + qy * qw) * tz
    )
    result.transform.translation.y = -(
        2 * (qx * qy + qz * qw) * tx
        + (1 - 2 * (qx * qx + qz * qz)) * ty
        + 2 * (qy * qz - qx * qw) * tz
    )
    result.transform.translation.z = -(
        2 * (qx * qz - qy * qw) * tx
        + 2 * (qy * qz + qx * qw) * ty
        + (1 - 2 * (qx * qx + qy * qy)) * tz
    )
    return result


class WorldFramePublisher(Node):
    def __init__(self):
        super().__init__('world_frame_publisher')
        self.world_frame = self.declare_parameter('world_frame', 'world').value
        self.root_frame = self.declare_parameter('root_frame', 'pelvis').value
        self.anchor_frame = self.declare_parameter('anchor_frame', 'torso_link').value
        rate = self.declare_parameter('rate', 50.0).value
        if not all((self.world_frame, self.root_frame, self.anchor_frame)):
            raise ValueError('world_frame, root_frame and anchor_frame must be nonempty')
        if len({self.world_frame, self.root_frame, self.anchor_frame}) != 3:
            raise ValueError('world_frame, root_frame and anchor_frame must be distinct')
        if not math.isfinite(rate) or rate <= 0.0:
            raise ValueError('rate must be finite and positive')

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.last_stamp = None
        self.timer = self.create_timer(1.0 / rate, self.publish_world_transform)

    def publish_world_transform(self):
        try:
            root_to_anchor = self.buffer.lookup_transform(
                self.root_frame,
                self.anchor_frame,
                Time(),
            )
            # Broadcast only new joint-state samples. Waiting in this callback
            # would also block the listener in the single-threaded executor.
            stamp = root_to_anchor.header.stamp
            if (stamp.sec or stamp.nanosec) and stamp == self.last_stamp:
                return
            world_to_root = inverse_transform(root_to_anchor)
            world_to_root.header.frame_id = self.world_frame
            world_to_root.child_frame_id = self.root_frame
            self.broadcaster.sendTransform(world_to_root)
            self.last_stamp = world_to_root.header.stamp
        except (TransformException, ValueError) as error:
            self.get_logger().warn(
                f'Waiting for {self.root_frame} -> {self.anchor_frame}: {error}',
                throttle_duration_sec=2.0,
            )


def main():
    rclpy.init()
    node = None
    try:
        node = WorldFramePublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
