from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from dharma_health.utils.launch_params import node_overrides
import dharma_utils.ros.launch as dl
from launch import LaunchDescription

NODE = 'health_monitor_node'


def config_file(name: str) -> str:
    """Return a file of the installed config/ folder."""
    return os.path.join(get_package_share_directory('dharma_health'), 'config', name)


def parameters(context) -> list:
    """Return [defaults, robot_params?, params_file?, non-empty overrides]; missing: fail."""
    params = [config_file('health_params.yaml')]
    for name in ('robot_params', 'params_file'):
        path = LaunchConfiguration(name).perform(context)
        if not path:
            continue
        if not os.path.isfile(path):
            raise FileNotFoundError(f'{name}:={path} does not exist')
        params.append(path)
    overrides = {}
    sim_time = LaunchConfiguration('use_sim_time').perform(context)
    if sim_time:
        overrides['use_sim_time'] = sim_time.lower() in ('true', '1', 'yes')
    return params + node_overrides(NODE, overrides)


def launch_setup(context):
    return [
        dl.node(
            package='dharma_health',
            executable=NODE,
            name=NODE,
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            parameters=parameters(context),
            ros_arguments=['--log-level', LaunchConfiguration('log_level')],
        )
    ]


def generate_launch_description():
    """Launch the health monitor."""
    return LaunchDescription(
        [
            DeclareLaunchArgument('params_file', default_value='', description='overrides'),
            DeclareLaunchArgument(
                'robot_params', default_value='', description='robot profile (robot.*)'
            ),
            DeclareLaunchArgument('use_sim_time', default_value='', description='true | false'),
            DeclareLaunchArgument('log_level', default_value='info'),
            OpaqueFunction(function=launch_setup),
        ]
    )
