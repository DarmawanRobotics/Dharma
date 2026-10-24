"""Launch the localization node with package defaults, robot profile and site overrides."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

import dharma_utils.ros.launch as dl
from launch import LaunchDescription

PACKAGE = 'dharma_localization'
NODE = 'localization_node'


def parameter_files(defaults: str, robot_params: str, params_file: str) -> list:
    """Return the parameter list: defaults, then the robot profile and params_file when set."""
    files = [defaults]
    files += [path for path in (robot_params.strip(), params_file.strip()) if path]
    return files


def overrides(values: dict) -> dict:
    """Return the non-empty launch overrides (empty ones never override)."""
    return {
        name: value.strip() if isinstance(value, str) else value
        for name, value in values.items()
        if not isinstance(value, str) or value.strip()
    }


def launch_node(context):
    """Build the node from the evaluated launch arguments."""
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    defaults = os.path.join(get_package_share_directory(PACKAGE), 'config', 'localization.yaml')
    params = parameter_files(defaults, arg('robot_params'), arg('params_file'))
    sim_time = arg('use_sim_time').strip().lower()
    extra = {'tags_file': arg('tags_file'), 'sites_dir': arg('sites_dir')}
    if sim_time:
        extra['use_sim_time'] = sim_time in ('true', '1', 'yes')
    return [
        dl.node(
            package=PACKAGE,
            executable='localization_node',
            name=NODE,
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            # also under the node's name: on Foxy only that beats the defaults file's section
            parameters=params + dl.node_overrides(NODE, overrides(extra)),
            ros_arguments=['--log-level', arg('log_level') or 'info'],
        )
    ]


def generate_launch_description():
    args = [
        ('params_file', '', 'site or product overrides (YAML); empty: package defaults only'),
        ('robot_params', '', 'robot profile (robot.* parameters) of the product'),
        ('use_sim_time', '', 'true with the simulator; empty: from the params files'),
        ('log_level', 'info', 'debug, info, warn, error'),
        ('tags_file', '', 'tags file at start; empty: from the params files'),
        ('sites_dir', '', 'sites directory; empty: from the params files'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in args]
        + [OpaqueFunction(function=launch_node)]
    )
