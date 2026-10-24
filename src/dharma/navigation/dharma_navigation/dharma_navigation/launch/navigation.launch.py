from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NODES = ('planner_node', 'path_loader_node', 'path_follower_node', 'obstacle_avoidance_node')


def _parameters(context) -> list:
    params = [
        os.path.join(
            get_package_share_directory('dharma_navigation'), 'config', 'navigation_params.yaml'
        )
    ]
    for name in ('robot_params', 'params_file'):
        path = LaunchConfiguration(name).perform(context)
        if path:
            params.append(path)
    sim_time = LaunchConfiguration('use_sim_time').perform(context)
    if sim_time:
        params.append({'use_sim_time': sim_time.lower() in ('true', '1', 'yes')})
    return params


def _nodes(context):
    params = _parameters(context)
    remaps = {
        'path_follower_node': [
            ('battery', LaunchConfiguration('battery_topic')),
            ('odom', LaunchConfiguration('odom_topic')),
        ]
    }
    return [
        Node(
            package='dharma_navigation',
            executable=name,
            name=name,
            output='screen',
            respawn=True,
            respawn_delay=1.0,
            parameters=params,
            remappings=remaps.get(name, []),
            arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
        )
        for name in NODES
    ]


def generate_launch_description():
    """Launch the planner, route loader, path follower and obstacle avoidance."""
    return LaunchDescription(
        [
            DeclareLaunchArgument('params_file', default_value='', description='overrides'),
            DeclareLaunchArgument(
                'robot_params', default_value='', description='robot profile (robot.*)'
            ),
            DeclareLaunchArgument('use_sim_time', default_value='', description='true | false'),
            DeclareLaunchArgument('log_level', default_value='info'),
            DeclareLaunchArgument(
                'battery_topic', default_value='battery', description='sensor_msgs/BatteryState'
            ),
            DeclareLaunchArgument(
                'odom_topic', default_value='odom', description='nav_msgs/Odometry (body twist)'
            ),
            OpaqueFunction(function=_nodes),
        ]
    )
