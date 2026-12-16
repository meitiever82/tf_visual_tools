'''
Author: Steve GUO
Date: 2026-12-15 11:54:51
LastEditors: Steve GUO
LastEditTime: 2026-12-15 20:22:56
Description: content
'''
#!/usr/bin/env python3
# Author: Steve GUO
# Date: 2026-12-11 12:00:06
# LastEditors: Steve GUO
# LastEditTime: 2026-12-13 20:05:00
# Description: content
"""Publish the Airy static TF tree from one node, matching the vehicle layout."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Create map -> odom -> base_link -> imu_link -> rslidar in one publisher."""
    use_sim_time = LaunchConfiguration('use_sim_time')
    tf_static_topic = LaunchConfiguration('tf_static_topic')
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock during rosbag replay; false is the live default'),
        DeclareLaunchArgument(
            'tf_static_topic', default_value='/tf_static',
            description='Topic to publish on; /tf_static_original when a proxy owns /tf_static'),
        Node(
            package='tf_visual_tools', executable='airy_static_tf_publisher.py',
            name='airy_static_tf_publisher',
            parameters=[{
                'use_sim_time': use_sim_time,
                'tf_static_topic': tf_static_topic,
                # 'x y z roll pitch yaw' (rad) or 'x y z qx qy qz qw'
                'map_to_odom': '0 0 0 0 0 0',
                'odom_to_base': '0 0 0 0 0 0',
                'base_to_imu': '0.0 0.0 0.0 3.1415 0.0 -1.5708',
                'imu_to_lidar':
                    '0.004250 0.004180 -0.004460 0.709757 -0.704427 0.004992 -0.001454',
            }]),
    ])
