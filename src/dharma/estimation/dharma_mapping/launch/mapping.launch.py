"""Launch grid_mapper_node, site_manager_node and route_recorder_node."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from dharma_mapping.utils.launch_params import node_overrides
import dharma_utils.ros.launch as dl
from launch import LaunchDescription

PACKAGE = 'dharma_mapping'
NODES = ('grid_mapper_node', 'site_manager_node', 'route_recorder_node')
# launch argument -> (parameter, nodes it applies to); empty arguments never override files
OVERRIDES = {
    'sites_dir': ('sites_dir', NODES),
    'site': ('site', ('site_manager_node',)),
    'start_mapping': ('start_mapping', ('site_manager_node',)),
}


def compose(default: str, files: list[str], values: dict[str, str], node: str) -> list:
    """Return [package defaults, robot_params?, params_file?, non-empty overrides of node]."""
    out = [default]
    for path in (f.strip() for f in files):
        if path and path != default:
            if not os.path.isfile(path):
                raise FileNotFoundError(f'parameter file {path} does not exist')
            out.append(path)
    overrides = {}
    for argument, (name, nodes) in OVERRIDES.items():
        value = values.get(argument, '').strip()
        if value and node in nodes:
            overrides[name] = value.lower() == 'true' if name == 'start_mapping' else value
    sim_time = values.get('use_sim_time', '').strip().lower()
    if sim_time:
        overrides['use_sim_time'] = sim_time == 'true'
    return out + node_overrides(node, overrides)


def _nodes(context):
    share = get_package_share_directory(PACKAGE)
    default = os.path.join(share, 'config', 'mapping_params.yaml')
    files = [LaunchConfiguration(n).perform(context) for n in ('robot_params', 'params_file')]
    names = (*OVERRIDES, 'use_sim_time')
    values = {n: LaunchConfiguration(n).perform(context) for n in names}
    log = ['--log-level', LaunchConfiguration('log_level').perform(context)]
    return [
        dl.node(
            package=PACKAGE,
            executable=node,
            name=node,
            output='screen',
            parameters=compose(default, files, values, node),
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
            DeclareLaunchArgument('use_sim_time', default_value=''),
            DeclareLaunchArgument('log_level', default_value='info'),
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
