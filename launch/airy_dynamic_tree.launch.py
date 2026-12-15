# Author: Steve GUO
# Date: 2026-12-11 13:51:08
# LastEditors: Steve GUO
# LastEditTime: 2026-12-15 12:45:00
# Description: content
"""Publish the Airy TF tree dynamically on /tf."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Create map -> odom -> base_link -> imu_link -> rslidar at a fixed rate."""
    use_sim_time = LaunchConfiguration('use_sim_time')
    tf_topic = LaunchConfiguration('tf_topic')
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock during rosbag replay; false for live sensors'),
        DeclareLaunchArgument(
            'tf_topic', default_value='/tf',
            description='Topic to publish on; /tf_original when a proxy owns /tf'),
        Node(
            package='tf_visual_tools', executable='airy_dynamic_tf_publisher.py',
            name='airy_dynamic_tf_publisher',
            parameters=[{
                'use_sim_time': use_sim_time,
                'tf_topic': tf_topic,
                'period': 0.02,
                'map_to_odom': '0 0 0 0 0 0',
                'odom_to_base': '0 0 0 0 0 0',
                'base_to_imu': '0.0 0.0 0.0 3.1415 0.0 -1.5708',
                'imu_to_lidar':
                    '0.004250 0.004180 -0.004460 0.709757 -0.704427 0.004992 -0.001454',
            }]),
    ])
