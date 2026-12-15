"""Launch generic RViz and its generic TF publisher."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Create generic GUI and publisher without system-specific assumptions."""
    package_dir = get_package_share_directory('tf_visual_tools')
    rviz_file = LaunchConfiguration('rviz_file')
    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz_file',
            default_value=os.path.join(package_dir, 'launch', 'boonray.rviz'),
            description='RViz display config'),
        DeclareLaunchArgument(
            'start_rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument(
            'manage_existing_tf', default_value='false',
            description='Own /tf and /tf_static and forward the tree cached from the '
                        'original topics; false publishes adjustments directly'),
        DeclareLaunchArgument(
            'forwarding_enabled', default_value='true',
            description='Forward the original TF; false keeps the proxy silent until '
                        'forwarding_enabled is set to true at runtime'),
        Node(
            package='rviz2', executable='rviz2',
            arguments=['--display-config', rviz_file], output='screen',
            condition=IfCondition(LaunchConfiguration('start_rviz')),
        ),
        Node(
            package='tf_visual_tools', executable='tf_publisher_node',
            output='screen',
            parameters=[{
                'manage_existing_tf': LaunchConfiguration('manage_existing_tf'),
                'forwarding_enabled': LaunchConfiguration('forwarding_enabled'),
            }],
        ),
    ])
