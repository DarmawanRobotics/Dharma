from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    params = [
        os.path.join(
            get_package_share_directory('dharma_control'), 'config', 'control_params.yaml'
        )
    ]
    for name in ('robot_params', 'params_file'):
        path = LaunchConfiguration(name).perform(context)
        if path:
            params.append(path)
    sim_time = LaunchConfiguration('use_sim_time').perform(context)
    if sim_time:
        params.append({'use_sim_time': sim_time.lower() in ('true', '1', 'yes')})
    cmd_vel = LaunchConfiguration('cmd_vel_topic').perform(context)
    remappings = [('cmd_vel', cmd_vel)] if cmd_vel else []
    return [
        Node(
            package='dharma_control',
            executable='control_mux_node',
            name='control_mux_node',
            output='screen',
            respawn=True,
            respawn_delay=1.0,
            parameters=params,
            remappings=remappings,
            arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
        )
    ]


def generate_launch_description():
    """Launch the control mux: the only publisher of the robot's cmd_vel."""
    return LaunchDescription(
        [
            DeclareLaunchArgument('params_file', default_value='', description='overrides'),
            DeclareLaunchArgument(
                'robot_params', default_value='', description='robot profile (robot.*)'
            ),
            DeclareLaunchArgument('use_sim_time', default_value='', description='true | false'),
            DeclareLaunchArgument('log_level', default_value='info'),
            DeclareLaunchArgument(
                'cmd_vel_topic', default_value='', description='empty: cmd_vel in the namespace'
            ),
            OpaqueFunction(function=_nodes),
        ]
    )
