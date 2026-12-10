import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    package_dir = get_package_share_directory('tf_visual_tools')

    rviz_file = LaunchConfiguration('rviz_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz_file',
            default_value=os.path.join(package_dir, 'launch', 'boonray.rviz'),
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['--display-config', rviz_file],
            output='screen',
        ),

        Node(
            package='tf_visual_tools',
            executable='tf_publisher_node',
            output='screen',
        ),
    ])