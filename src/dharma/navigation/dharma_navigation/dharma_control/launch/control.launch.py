from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

import dharma_utils.ros.launch as dl

NODE = 'control_mux_node'


def overrides(use_sim_time: str) -> dict:
    """Return the parameters set by launch arguments (an empty argument never overrides)."""
    sim_time = use_sim_time.strip().lower()
    return {'use_sim_time': sim_time in ('true', '1', 'yes')} if sim_time else {}


def parameters(defaults: str, files, values: dict) -> list:
    """Return the parameters: defaults, the set files, then the launch arguments (they win)."""
    return [defaults, *(f.strip() for f in files if f.strip()), *dl.node_overrides(NODE, values)]


def _nodes(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    defaults = os.path.join(
        get_package_share_directory('dharma_control'), 'config', 'control_params.yaml'
    )
    files = (arg('robot_params'), arg('params_file'))
    cmd_vel = arg('cmd_vel_topic').strip()
    return [
        dl.node(
            package='dharma_control',
            executable=NODE,
            name=NODE,
            output='screen',
            respawn=True,
            respawn_delay=1.0,
            parameters=parameters(defaults, files, overrides(arg('use_sim_time'))),
            remappings=[('cmd_vel', cmd_vel)] if cmd_vel else [],
            ros_arguments=['--log-level', arg('log_level') or 'info'],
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
