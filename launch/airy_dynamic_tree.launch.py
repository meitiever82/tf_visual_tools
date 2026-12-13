# Author: Steve GUO
# Date: 2026-12-11 13:51:08
# LastEditors: Steve GUO
# LastEditTime: 2026-12-11 13:53:00
# Description: content
"""Publish the Airy TF tree dynamically on /tf."""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from tf2_ros import TransformBroadcaster


def make_tf(parent, child, xyz, rpy=None, quaternion=None):
    tf = TransformStamped()
    tf.header.frame_id = parent
    tf.child_frame_id = child
    translation = tf.transform.translation
    translation.x, translation.y, translation.z = map(float, xyz)
    if quaternion is not None:
        tf.transform.rotation.x, tf.transform.rotation.y, \
            tf.transform.rotation.z, tf.transform.rotation.w = quaternion
    else:
        roll, pitch, yaw = rpy
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        tf.transform.rotation.w = cr * cp * cy + sr * sp * sy
        tf.transform.rotation.x = sr * cp * cy - cr * sp * sy
        tf.transform.rotation.y = cr * sp * cy + sr * cp * sy
        tf.transform.rotation.z = cr * cp * sy - sr * sp * cy
    return tf


def launch_setup(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    rclpy.init()
    node = rclpy.create_node('airy_dynamic_tf_publisher')
    node.set_parameters([rclpy.parameter.Parameter(
        'use_sim_time', rclpy.parameter.Parameter.Type.BOOL, use_sim_time)])
    broadcaster = TransformBroadcaster(node)
    transforms = [
        make_tf('map', 'odom', (0, 0, 0), rpy=(0, 0, 0)),
        make_tf('odom', 'base_link', (0, 0, 0), rpy=(0, 0, 0)),
        make_tf('base_link', 'imu_link', (0, 0, 0), rpy=(3.1415, 0, -1.5708)),
        make_tf('imu_link', 'rslidar', (0.004250, 0.004180, -0.004460),
                quaternion=(0.709757, -0.704427, 0.004992, -0.001454)),
    ]

    def publish():
        stamp = node.get_clock().now().to_msg()
        for tf in transforms:
            tf.header.stamp = stamp
        broadcaster.sendTransform(transforms)

    node.create_timer(0.02, publish)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return []


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
