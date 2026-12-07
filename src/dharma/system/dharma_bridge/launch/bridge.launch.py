from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

import dharma_utils.ros.launch as dl
from launch import LaunchDescription

NODE = 'bridge_node'


def config_file(name: str) -> str:
    """Return a file of the installed config/ folder."""
    return os.path.join(get_package_share_directory('dharma_bridge'), 'config', name)


def parameters(context) -> list:
    """Return [defaults, robot_params?, params_file?, overrides]; a missing set file fails."""
    files = [LaunchConfiguration(n).perform(context) for n in ('robot_params', 'params_file')]
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    # '/**/bridge_node' reaches the node in any namespace; Foxy matches only '/**' and the full
    # name, so there each file becomes a copy for this node in the namespace PushRosNamespace set
    return dl.parameters(
        NODE,
        config_file('bridge_params.yaml'),
        files,
        use_sim_time=use_sim_time,
        namespace=dl.node_namespace(context),
    )


def launch_setup(context):
    return [
        dl.node(
            package='dharma_bridge',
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
    """Launch the bridge."""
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
