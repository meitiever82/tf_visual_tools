#!/usr/bin/env python3
"""Small executable for isolated takeover tests, never used on a vehicle."""
import os
from pathlib import Path
import sys

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
import tf2_ros


def main():
    rclpy.init()
    node = rclpy.create_node(
        'tf_takeover_fixture', automatically_declare_parameters_from_overrides=True)
    if not node.has_parameter('fixture_value'):
        node.declare_parameter('fixture_value', 'default')
    fixture_value = node.get_parameter('fixture_value').value
    node.get_logger().info('fixture_value=' + str(fixture_value))
    context_output = os.environ.get('TAKEOVER_CONTEXT_OUTPUT')
    if context_output:
        Path(context_output).write_text(
            os.getcwd() + '\n' + os.environ.get('ROS_DOMAIN_ID', '') + '\n' +
            os.environ.get('ROS_LOCALHOST_ONLY', '') + '\n' + str(fixture_value) + '\n')
    dynamic = tf2_ros.TransformBroadcaster(node)
    static = tf2_ros.StaticTransformBroadcaster(node)
    message = TransformStamped()
    message.header.frame_id = 'fixture_base'
    message.child_frame_id = 'fixture_lidar'
    message.transform.translation.x = 1.5
    message.transform.rotation.w = 1.0
    static.sendTransform(message)

    def publish():
        message.header.stamp = node.get_clock().now().to_msg()
        message.child_frame_id = 'fixture_odom'
        dynamic.sendTransform(message)
        message.child_frame_id = 'fixture_lidar'

    timer = node.create_timer(0.05, publish)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_timer(timer)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
    sys.exit(0)
