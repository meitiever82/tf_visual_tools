"""Safe, read-only LiDAR calibration UI.

This launch does NOT republish existing TF and does NOT alter vehicle nodes.
Use isolate_static_tf_publisher.sh separately, only with a stationary vehicle.
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg = get_package_share_directory('tf_visual_tools')
    return LaunchDescription([
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(pkg, 'launch', 'shitoumei_1163.rviz')),
        DeclareLaunchArgument('start_publisher', default_value='false',
                              description='Only for generic standalone use; never for the vehicle calibration proxy.'),
        Node(package='tf_visual_tools', executable='tf_publisher_node', output='screen',
             parameters=[{'manage_existing_tf': False}],
             condition=IfCondition(LaunchConfiguration('start_publisher'))),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['--display-config', LaunchConfiguration('rviz_config')],
             remappings=[('/rviz_tf_create', '/rviz_tf_calibration_create'),
                         ('/rviz_tf_enable', '/rviz_tf_calibration_enable'),
                         ('/rviz_tf_update', '/rviz_tf_calibration_update'),
                         ('/rviz_tf_remove', '/rviz_tf_calibration_remove')]),
    ])
