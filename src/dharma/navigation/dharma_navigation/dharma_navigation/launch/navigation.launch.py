from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

import dharma_utils.ros.launch as dl

NODES = (
    'planner_node',
    'path_loader_node',
    'path_follower_node',
    'obstacle_avoidance_node',
    'docking_node',
)


def overrides(use_sim_time: str) -> dict:
    """Return the parameters set by launch arguments (an empty argument never overrides)."""
    sim_time = use_sim_time.strip().lower()
    return {'use_sim_time': sim_time in ('true', '1', 'yes')} if sim_time else {}


def parameters(defaults: str, files, values: dict, node: str) -> list:
    """Return node's parameters: defaults, the set files, then the launch arguments (they win)."""
    return [defaults, *(f.strip() for f in files if f.strip()), *dl.node_overrides(node, values)]


def _nodes(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    defaults = os.path.join(
        get_package_share_directory('dharma_navigation'), 'config', 'navigation_params.yaml'
    )
    files = (arg('robot_params'), arg('params_file'))
    values = overrides(arg('use_sim_time'))
    remaps = {
        'path_follower_node': [('battery', arg('battery_topic')), ('odom', arg('odom_topic'))],
        'docking_node': [('battery', arg('battery_topic'))],
    }
    return [
        dl.node(
            package='dharma_navigation',
            executable=name,
            name=name,
            output='screen',
            respawn=True,
            respawn_delay=1.0,
            parameters=parameters(defaults, files, values, name),
            remappings=remaps.get(name, []),
            ros_arguments=['--log-level', arg('log_level') or 'info'],
        )
        for name in NODES
    ]


def generate_launch_description():
    """Launch the planner, route loader, path follower, obstacle avoidance and docking."""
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
