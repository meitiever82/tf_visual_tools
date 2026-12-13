#!/usr/bin/env python3
# Author: Steve GUO
# Date: 2026-12-11 12:00:06
# LastEditors: Steve GUO
# LastEditTime: 2026-12-11 13:57:09
# Description: content
"""Publish the Airy system's static TF tree without a tool-specific proxy."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Create map -> odom -> base_link -> imu_link -> rslidar."""
    base_to_imu = {
        'x': '0.0', 'y': '0.0', 'z': '0.0',
        'roll': '3.1415', 'pitch': '0.0', 'yaw': '-1.5708',
    }
    imu_to_lidar = {
        'x': '0.004250', 'y': '0.004180', 'z': '-0.004460',
        'qx': '0.709757', 'qy': '-0.704427',
        'qz': '0.004992', 'qw': '-0.001454',
    }
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use /clock during rosbag replay; false for live sensors'),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='static_tf_map_to_odom',
            arguments=['--x', '0', '--y', '0', '--z', '0',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'map', '--child-frame-id', 'odom'],
            parameters=[{'use_sim_time': use_sim_time}]),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='static_tf_odom_to_base',
            arguments=['--x', '0', '--y', '0', '--z', '0',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'odom', '--child-frame-id', 'base_link'],
            parameters=[{'use_sim_time': use_sim_time}]),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='static_tf_base_to_imu',
            arguments=['--x', base_to_imu['x'], '--y', base_to_imu['y'],
                       '--z', base_to_imu['z'], '--roll', base_to_imu['roll'],
                       '--pitch', base_to_imu['pitch'], '--yaw', base_to_imu['yaw'],
                       '--frame-id', 'base_link', '--child-frame-id', 'imu_link'],
            parameters=[{'use_sim_time': use_sim_time}]),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='static_tf_imu_to_lidar',
            arguments=[imu_to_lidar['x'], imu_to_lidar['y'], imu_to_lidar['z'],
                       imu_to_lidar['qx'], imu_to_lidar['qy'],
                       imu_to_lidar['qz'], imu_to_lidar['qw'], 'imu_link', 'rslidar'],
            parameters=[{'use_sim_time': use_sim_time}]),
    ])
