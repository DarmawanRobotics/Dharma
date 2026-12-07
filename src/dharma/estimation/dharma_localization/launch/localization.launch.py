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


def launch_node(context):
    """Build the node from the evaluated launch arguments."""
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    defaults = os.path.join(get_package_share_directory(PACKAGE), 'config', 'localization.yaml')
    # [defaults, robot_params, params_file, set arguments]; the set arguments come last, so they
    # win on every distro. Foxy gets a copy of each file keyed '/**' for this node alone; the
    # namespace lets it refuse a file that names the node both '/**/<node>' and by full name
    parameters = dl.parameters(
        NODE,
        defaults,
        (arg('robot_params'), arg('params_file')),
        {'tags_file': arg('tags_file'), 'sites_dir': arg('sites_dir')},
        use_sim_time=arg('use_sim_time'),
        namespace=dl.node_namespace(context),
    )
    return [
        dl.node(
            package=PACKAGE,
            executable='localization_node',
            name=NODE,
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            parameters=parameters,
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
