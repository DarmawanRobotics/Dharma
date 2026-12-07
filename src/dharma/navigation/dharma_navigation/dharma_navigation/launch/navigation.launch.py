from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from dharma_navigation.utils.startup import stop_on_config_error
import dharma_utils.ros.launch as dl

NODES = (
    'planner_node',
    'path_loader_node',
    'path_follower_node',
    'obstacle_avoidance_node',
    'docking_node',
)


def _nodes(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    defaults = os.path.join(
        get_package_share_directory('dharma_navigation'), 'config', 'navigation_params.yaml'
    )
    files = (arg('robot_params'), arg('params_file'))
    remaps = {
        'path_follower_node': [('battery', arg('battery_topic')), ('odom', arg('odom_topic'))],
        'docking_node': [('battery', arg('battery_topic'))],
    }
    overrides = {'path_loader_node': {'sites_dir': arg('sites_dir')}}
    docking = dl.boolean(arg('docking'), 'docking')
    namespace = dl.node_namespace(context)  # the one PushRosNamespace set, '' at the root
    nodes = [
        dl.node(
            package='dharma_navigation',
            executable=name,
            name=name,
            output='screen',
            respawn=True,
            respawn_delay=1.0,
            # [defaults, robot_params, params_file, set arguments]; '/**/<node>' sections reach
            # the node in any namespace; Foxy matches only '/**' and the full name, so there each
            # file becomes a copy for this node; the arguments also go under the full name
            parameters=dl.parameters(
                name,
                defaults,
                files,
                overrides.get(name),
                use_sim_time=arg('use_sim_time'),
                namespace=namespace,
            ),
            remappings=remaps.get(name, []),
            ros_arguments=['--log-level', arg('log_level') or 'info'],
        )
        for name in NODES
        if docking or name != 'docking_node'
    ]
    # a configuration error at start ends the launch: a respawn would only repeat it
    return nodes + [stop_on_config_error(node) for node in nodes]


def generate_launch_description():
    """Launch the planner, route loader, path follower, obstacle avoidance; docking on request."""
    return LaunchDescription(
        [
            DeclareLaunchArgument('params_file', default_value='', description='overrides'),
            DeclareLaunchArgument(
                'robot_params', default_value='', description='robot profile (robot.*)'
            ),
            DeclareLaunchArgument('use_sim_time', default_value='', description='true | false'),
            DeclareLaunchArgument('log_level', default_value='info'),
            DeclareLaunchArgument(
                'docking', default_value='false', description='start docking_node: true | false'
            ),
            DeclareLaunchArgument(
                'sites_dir', default_value='', description='routes directory; empty: the default'
            ),
            DeclareLaunchArgument(
                'battery_topic', default_value='battery', description='sensor_msgs/BatteryState'
            ),
            DeclareLaunchArgument(
                'odom_topic', default_value='odom', description='nav_msgs/Odometry (body twist)'
            ),
            OpaqueFunction(function=_nodes),
        ]
    )
