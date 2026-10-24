"""
Launch the simulated robot; optionally draw a site from its world and start RViz.

    ros2 launch dharma_sim sim.launch.py robot_params:=robot.yaml
    ros2 launch dharma_sim sim.launch.py scenario:=person_crossing site:=mall_loop
    ros2 topic pub --once /sim/obstacles geometry_msgs/msg/PoseArray \
        "{poses: [{position: {x: 2.0, y: -3.0}}]}"

A product starts it from its own bringup next to the stack (odometry external).
"""

from __future__ import annotations

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from dharma_sim.core.site_fixture import write_site
from dharma_sim.core.world import World
from dharma_sim.utils.files import DEFAULT_WORLD, resolve
from dharma_sim.utils.launch_params import node_overrides
from dharma_utils.io import SiteLayout, read_route
import dharma_utils.ros.launch as dl
from launch import LaunchDescription

PACKAGE = 'dharma_sim'
NODE = 'sim_robot_node'


def parameter_files(defaults: str, robot_params: str, params_file: str) -> list:
    """Return the parameter list: defaults, then the robot profile and params_file when set."""
    return [defaults] + [path for path in (robot_params.strip(), params_file.strip()) if path]


def overrides(values: dict) -> dict:
    """Return the non-empty launch overrides (empty ones never override)."""
    kept = {k: v.strip() for k, v in values.items() if isinstance(v, str) and v.strip()}
    kept.update({k: v for k, v in values.items() if isinstance(v, bool)})
    return kept


def draw_site(world_path: str, sites_dir: str, site: str) -> bool:
    """Write the site (map, tags, the world's route) unless it already has a map."""
    world = World.from_yaml(world_path)
    stem = os.path.splitext(os.path.basename(world_path))[0]
    route = os.path.join(get_package_share_directory(PACKAGE), 'config', 'routes', f'{stem}.csv')
    routes = {stem: read_route(route)} if os.path.isfile(route) else {}
    return write_site(world, SiteLayout(sites_dir, site), routes)


def rviz_node(ns: str) -> Node:
    """Return RViz with the dharma_rviz layout when that package is installed."""
    try:
        config = os.path.join(get_package_share_directory('dharma_rviz'), 'rviz', 'robot.rviz')
    except PackageNotFoundError:
        config = ''
    return Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', config] if config else [],
        remappings=[('battery', f'/{ns}/battery'), ('cmd_vel', f'/{ns}/cmd_vel')],
        output='log',
    )


def launch_setup(context):
    """Build the actions from the evaluated launch arguments."""
    arg = lambda name: LaunchConfiguration(name).perform(context).strip()  # noqa: E731
    defaults = os.path.join(get_package_share_directory(PACKAGE), 'config', 'sim.yaml')
    params = parameter_files(defaults, arg('robot_params'), arg('params_file'))
    extra = {
        'world_file': arg('world'),
        'scenario_file': arg('scenario'),
        'robot_ns': arg('robot_ns'),
    }
    if arg('use_sim_time'):
        extra['use_sim_time'] = arg('use_sim_time').lower() in ('true', '1', 'yes')
    actions = [
        dl.node(
            package=PACKAGE,
            executable=NODE,
            name=NODE,
            output='screen',
            parameters=params + node_overrides(NODE, overrides(extra)),
            ros_arguments=['--log-level', arg('log_level') or 'info'],
        )
    ]
    if arg('site'):
        draw_site(resolve(arg('world') or DEFAULT_WORLD, 'worlds'), arg('sites_dir'), arg('site'))
    if arg('rviz').lower() == 'true':
        actions.append(rviz_node(arg('robot_ns') or 'robot'))
    return actions


def generate_launch_description():
    args = [
        ('params_file', '', 'parameters on top of the package defaults (YAML)'),
        ('robot_params', '', 'robot profile (robot.* parameters) of the product'),
        ('use_sim_time', '', 'empty: from the params files'),
        ('log_level', 'info', 'debug, info, warn, error'),
        ('world', '', 'world file or name in config/worlds; empty: params files (mall_loop)'),
        ('scenario', '', 'scenario file or name in config/scenarios; empty: params files'),
        ('robot_ns', '', 'driver namespace; empty: params files (robot)'),
        ('site', '', 'draw this site (map, tags, route) from the world when it has no map'),
        ('sites_dir', '/tmp/dharma_sim/sites', 'where site:= is drawn'),
        ('rviz', 'false', 'RViz with the dharma_rviz layout'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in args]
        + [OpaqueFunction(function=launch_setup)]
    )
