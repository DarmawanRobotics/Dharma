from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from dharma_control.utils.startup import stop_on_config_error
import dharma_utils.ros.launch as dl

NODE = 'control_mux_node'


def _nodes(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    defaults = os.path.join(
        get_package_share_directory('dharma_control'), 'config', 'control_params.yaml'
    )
    files = (arg('robot_params'), arg('params_file'))
    cmd_vel = arg('cmd_vel_topic').strip()
    mux = dl.node(
        package='dharma_control',
        executable=NODE,
        name=NODE,
        output='screen',
        respawn=True,
        respawn_delay=1.0,
        # [defaults, robot_params, params_file, use_sim_time]; '/**/<node>' sections reach the
        # node in any namespace; Foxy matches only '/**' and the full name, so there each file
        # becomes a copy for this node; the argument also goes under the full name
        parameters=dl.parameters(
            NODE,
            defaults,
            files,
            use_sim_time=arg('use_sim_time'),
            namespace=dl.node_namespace(context),  # the one PushRosNamespace set, '' at the root
        ),
        remappings=[('cmd_vel', cmd_vel)] if cmd_vel else [],
        ros_arguments=['--log-level', arg('log_level') or 'info'],
    )
    # a configuration error at start ends the launch: a respawn would only repeat it
    return [mux, stop_on_config_error(mux)]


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
