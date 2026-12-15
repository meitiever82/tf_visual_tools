# Author: Steve GUO
# Date: 2026-12-15 11:32:00
# LastEditors: Steve GUO
# LastEditTime: 2026-12-15 12:32:00
# Description: content
r"""
Run the TF calibration proxy together with the TF source it forwards.

The proxy owns /tf and /tf_static. Everything started from ``tf_source_launch``
is redirected to /tf_original and /tf_static_original, so one edge can be
overridden while the rest of the tree keeps flowing through the proxy.

``tf_source_launch`` defaults to ``none``: start the tree yourself in a second
terminal, which keeps the choice between the static and the dynamic tree in your
hands. The proxy prints the exact command at startup. Both tree launch files
default to the real /tf and /tf_static, so the topic override is required --
without it they collide with the proxy.

For the static tree, one command line::

  ros2 launch tf_visual_tools airy_tf_tree.launch.py \
    tf_static_topic:=/tf_static_original use_sim_time:=false

For the dynamic tree, one command line::

  ros2 launch tf_visual_tools airy_dynamic_tree.launch.py \
    tf_topic:=/tf_original use_sim_time:=false

Pass ``tf_source_launch:=airy_tf_tree.launch.py`` to have this launch start the
static tree itself; that is the one-command form.

Two redirection mechanisms are applied because they cover different node types:

* ``SetRemap`` for nodes launched as separate executables (any publisher,
  including a vendor launch file);
* ``tf_topic`` / ``tf_static_topic`` launch arguments for nodes created inside
  the launch process, which a launch-level remap cannot reach.

Starting the source without those topic overrides makes it publish on the real
/tf and /tf_static and collide with the proxy: /tf_static then has two
publishers and the proxy receives nothing on /tf_static_original.

A publisher started elsewhere on the same ROS domain cannot be redirected, and
TF2 keeps whichever parent it sees first, so the override would look like a
no-op. Set ``domain_id`` to move this whole launch -- proxy, source and RViz --
onto a private domain and leave any other stack untouched.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap

ORIGINAL_TOPICS = [('/tf', '/tf_original'), ('/tf_static', '/tf_static_original')]


def isolate_domain(context, *args, **kwargs):
    """Move every node of this launch onto a private ROS domain, if requested."""
    domain = LaunchConfiguration('domain_id').perform(context).strip()
    if domain in ('', 'inherit'):
        return []
    return [
        SetEnvironmentVariable('ROS_DOMAIN_ID', domain),
        LogInfo(msg='Running this TF stack on ROS_DOMAIN_ID=' + domain +
                ' so other publishers cannot override it.'),
    ]


def launch_source(context, *args, **kwargs):
    """Include the TF source inside a scope that redirects its TF topics."""
    source = LaunchConfiguration('tf_source_launch').perform(context).strip()
    if source in ('', 'none'):
        domain = LaunchConfiguration('domain_id').perform(context).strip()
        prefix = '' if domain in ('', 'inherit') else 'ROS_DOMAIN_ID=' + domain + ' '
        return [LogInfo(msg=(
            'No TF source started here. In another terminal run exactly one of:\n'
            '  ' + prefix + 'ros2 launch tf_visual_tools airy_tf_tree.launch.py '
            'tf_static_topic:=/tf_static_original use_sim_time:=false\n'
            '  ' + prefix + 'ros2 launch tf_visual_tools airy_dynamic_tree.launch.py '
            'tf_topic:=/tf_original use_sim_time:=false\n'
            'The topic override is required; without it the tree would publish on the '
            'real /tf and /tf_static and collide with this proxy.'))]
    if not os.path.isabs(source):
        source = os.path.join(
            get_package_share_directory('tf_visual_tools'), 'launch', source)
    return [GroupAction(scoped=True, actions=[
        SetRemap(src=topic, dst=original) for topic, original in ORIGINAL_TOPICS
    ] + [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(source),
        launch_arguments=[
            ('tf_topic', '/tf_original'),
            ('tf_static_topic', '/tf_static_original'),
            ('use_sim_time', LaunchConfiguration('use_sim_time')),
        ],
    )])]


def generate_launch_description():
    """Create the proxy, the redirected TF source and RViz."""
    package_dir = get_package_share_directory('tf_visual_tools')
    return LaunchDescription([
        DeclareLaunchArgument(
            'domain_id', default_value='inherit',
            description='Private ROS_DOMAIN_ID for this stack; inherit keeps the current one'),
        DeclareLaunchArgument(
            'tf_source_launch', default_value='none',
            description='Launch file started here for the TF tree; none leaves it to you'),
        DeclareLaunchArgument(
            'forwarding_enabled', default_value='true',
            description='Forward the original TF at once; false waits for the operator'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock during rosbag replay; false for live sensors'),
        DeclareLaunchArgument(
            'start_rviz', default_value='true',
            description='Start RViz after the proxy services are available'),
        DeclareLaunchArgument(
            'rviz_file',
            default_value=os.path.join(package_dir, 'launch', 'boonray.rviz')),
        # Must precede every Node so the children inherit the new domain.
        OpaqueFunction(function=isolate_domain),
        Node(
            package='tf_visual_tools', executable='tf_publisher_node',
            name='tf_calibration_proxy', output='screen',
            parameters=[{
                'manage_existing_tf': True,
                'forwarding_enabled': LaunchConfiguration('forwarding_enabled'),
            }],
        ),
        LogInfo(msg=[
            'TF calibration proxy owns /tf and /tf_static; the source publishes ',
            '/tf_original and /tf_static_original.',
        ]),
        OpaqueFunction(function=launch_source),
        # The GUI decides proxy or normal mode once, at construction, by waiting
        # two seconds for the snapshot services. Start it only after the proxy.
        TimerAction(period=3.0, actions=[
            Node(
                package='rviz2', executable='rviz2',
                arguments=['--display-config', LaunchConfiguration('rviz_file')],
                output='screen',
                condition=IfCondition(LaunchConfiguration('start_rviz')),
            ),
        ]),
    ])
