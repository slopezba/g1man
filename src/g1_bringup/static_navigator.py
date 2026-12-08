#!/usr/bin/env python3
"""Publish a fixed torso pose for the arms-only TPIK configuration."""

from math import cos, isfinite, sin

import rclpy
from rclpy.node import Node
from sura_msgs.msg import Navigator


class StaticNavigator(Node):

    def __init__(self):
        super().__init__('static_navigator')
        topic = self.declare_parameter('topic', '/g1/navigator').value
        rate = self.declare_parameter('rate', 50.0).value
        position = self.declare_parameter('position', [0.0, 0.0, 0.0]).value
        rpy = self.declare_parameter('rpy', [0.0, 0.0, 0.0]).value
        if not isfinite(rate) or rate <= 0.0:
            raise ValueError('rate must be finite and positive')
        if len(position) != 3 or len(rpy) != 3 or not all(map(isfinite, [*position, *rpy])):
            raise ValueError('position and rpy must each contain three finite values')

        self.msg = Navigator()
        pose = self.msg.position
        pose.position.x, pose.position.y, pose.position.z = position
        self.msg.rpy.x, self.msg.rpy.y, self.msg.rpy.z = rpy
        cr, cp, cy = [cos(angle / 2.0) for angle in rpy]
        sr, sp, sy = [sin(angle / 2.0) for angle in rpy]
        pose.orientation.x = sr * cp * cy - cr * sp * sy
        pose.orientation.y = cr * sp * cy + sr * cp * sy
        pose.orientation.z = cr * cp * sy - sr * sp * cy
        pose.orientation.w = cr * cp * cy + sr * sp * sy

        self.publisher = self.create_publisher(Navigator, topic, 10)
        # Navigator has no Header. TPIK timestamps receipt for its freshness check.
        self.timer = self.create_timer(1.0 / rate, self.publish_pose)

    def publish_pose(self):
        self.publisher.publish(self.msg)


def main():
    rclpy.init()
    node = None
    try:
        node = StaticNavigator()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
