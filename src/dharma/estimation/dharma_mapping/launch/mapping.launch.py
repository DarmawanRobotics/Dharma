"""Launch grid_mapper_node, site_manager_node and route_recorder_node."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

import dharma_utils.ros.launch as dl

PACKAGE = 'dharma_mapping'
NODES = ('grid_mapper_node', 'site_manager_node', 'route_recorder_node')
# launch argument -> (parameter, nodes it applies to); empty arguments never override files
OVERRIDES = {
    'sites_dir': ('sites_dir', NODES),
    'site': ('site', ('site_manager_node',)),
    'start_mapping': ('start_mapping', ('site_manager_node',)),
}


def compose(
    default: str, files: list[str], values: dict[str, str], node: str, namespace: str | None = None
) -> list:
    """Return [package defaults, robot_params?, params_file?, non-empty overrides of node]."""
    overrides = {
        name: values.get(argument, '')
        for argument, (name, nodes) in OVERRIDES.items()
        if node in nodes
    }
    if str(overrides.get('start_mapping', '')).strip():
        overrides['start_mapping'] = dl.boolean(overrides['start_mapping'], 'start_mapping')
    sim_time = values.get('use_sim_time', '')
    # a namespace ('' is the root) puts the launch arguments under the node's full name
    return dl.parameters(
        node, default, files, overrides, use_sim_time=sim_time, namespace=namespace
    )


def _nodes(context):
    share = get_package_share_directory(PACKAGE)
    default = os.path.join(share, 'config', 'mapping_params.yaml')
    files = [LaunchConfiguration(n).perform(context) for n in ('robot_params', 'params_file')]
    names = (*OVERRIDES, 'use_sim_time')
    values = {n: LaunchConfiguration(n).perform(context) for n in names}
    log = ['--log-level', LaunchConfiguration('log_level').perform(context)]
    namespace = dl.node_namespace(context)
    return [
        dl.node(
            package=PACKAGE,
            executable=node,
            name=node,
            output='screen',
            parameters=compose(default, files, values, node, namespace),
            ros_arguments=log,
            respawn=True,
            respawn_delay=2.0,
        )
        for node in NODES
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'params_file', default_value='', description='parameters on top of the defaults'
            ),
            DeclareLaunchArgument(
                'robot_params', default_value='', description='robot profile (robot.* params)'
            ),
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='',
                description='true with the simulator; empty: from the params files',
            ),
            DeclareLaunchArgument(
                'log_level', default_value='info', description='debug, info, warn, error'
            ),
            DeclareLaunchArgument(
                'sites_dir', default_value='', description='sites directory (empty: from files)'
            ),
            DeclareLaunchArgument(
                'site', default_value='', description='site to load (empty: from files / last)'
            ),
            DeclareLaunchArgument(
                'start_mapping', default_value='', description='true: map `site` when it is new'
            ),
            OpaqueFunction(function=_nodes),
        ]
    )
