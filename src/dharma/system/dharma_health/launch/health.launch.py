from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

import dharma_utils.ros.launch as dl

NODE = 'health_monitor_node'


def config_file(name: str) -> str:
    """Return a file of the installed config/ folder."""
    return os.path.join(get_package_share_directory('dharma_health'), 'config', name)


def parameters(context) -> list:
    """Return [defaults, robot_params?, params_file?, overrides]; a missing set file fails."""
    files = [LaunchConfiguration(n).perform(context) for n in ('robot_params', 'params_file')]
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    defaults = config_file('health_params.yaml')
    namespace = dl.node_namespace(context)  # the one PushRosNamespace set, '' at the root
    if namespace:
        return dl.parameters(NODE, defaults, files, use_sim_time=use_sim_time, namespace=namespace)
    # Foxy at the root: the arguments go under the bare node name, so they still win over a file
    # section 'health_monitor_node' (rcl keeps it apart from '/health_monitor_node')
    defaults = dl.defaults_file(defaults)
    return dl.parameters(NODE, defaults, files, use_sim_time=use_sim_time)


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
