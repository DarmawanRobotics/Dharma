"""Launch the simulated robot; optionally draw a site from its world and start RViz."""

from __future__ import annotations

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from dharma_sim.core.site_fixture import write_site
from dharma_sim.core.world import World
from dharma_sim.utils.files import DEFAULT_WORLD, ROBOT_FILE, SIM_FILE, SITES_DIR, resolve
from dharma_utils.io import SiteLayout, read_route
import dharma_utils.ros.launch as dl
from launch import LaunchDescription

PACKAGE = 'dharma_sim'
NODE = 'sim_robot_node'


def draw_site(world_path: str, sites_dir: str, site: str) -> bool:
    """Write the site (map, tags, the world's route) unless it already has a map."""
    world = World.from_yaml(world_path)
    stem = os.path.splitext(os.path.basename(world_path))[0]
    route = os.path.join(get_package_share_directory(PACKAGE), 'config', 'routes', f'{stem}.csv')
    routes = {stem: read_route(route)} if os.path.isfile(route) else {}
    return write_site(world, SiteLayout(sites_dir, site), routes)


def driver_remaps(ns: str) -> list[tuple[str, str]]:
    """Return RViz's remaps to the driver topics of ns (empty: relative names, no remap)."""
    ns = ns.strip('/')
    return [(name, f'/{ns}/{name}') for name in ('battery', 'cmd_vel')] if ns else []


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
        remappings=driver_remaps(ns),
        output='log',
    )


def _keys(section) -> set[str]:
    """Return the dotted parameter names a YAML section's ros__parameters set."""
    names, todo = set(), [('', (section or {}).get('ros__parameters') or {})]
    while todo:
        prefix, values = todo.pop()
        for name, value in values.items():
            key = f'{prefix}{name}'
            if isinstance(value, dict):
                todo.append((f'{key}.', value))
            else:
                names.add(key)
    return names


def _sections(data, prefix: str = '') -> dict:
    """Return a file's sections by the name rcl gives them (nested keys joined with '/')."""
    found = {}
    for key, value in data.items() if isinstance(data, dict) else ():
        name = f'{prefix.rstrip("/")}/{str(key).lstrip("/")}' if prefix else str(key)
        if isinstance(value, dict) and 'ros__parameters' in value:
            found[name] = value
        elif isinstance(value, dict):
            found.update(_sections(value, name))
    return found


def _matches(pattern: list[str], name: list[str]) -> bool:
    """Return whether the tokens of a section name match a node's ('*' one, '**' any number)."""
    if not pattern:
        return not name
    if pattern[0] == '**':
        return any(_matches(pattern[1:], name[i:]) for i in range(len(name) + 1))
    return bool(name) and pattern[0] in ('*', name[0]) and _matches(pattern[1:], name[1:])


def check_node_sections(paths, namespace: str = '') -> None:
    """Raise when a node section's key would lose to a '/**' value of this or an earlier file."""
    # rcl applies the sections in the order their names first appear; config/sim.yaml's
    # '/**/<node>' comes first, so a '/**' value hides the same key in it (H10, S1)
    node = dl.full_name(NODE, namespace).strip('/').split('/')
    ours = lambda name: name != '/**' and _matches(name.strip('/').split('/'), node)  # noqa: E731
    order, under_all = [f'/**/{NODE}'], set()
    for file in (os.path.expanduser(p.strip()) for p in paths):
        if not os.path.isfile(file):
            continue  # an empty one is not set; dl.parameters refuses a missing one
        with open(file) as f:
            data = _sections(yaml.safe_load(f))
        order += [name for name in data if name not in order]
        under_all |= _keys(data.get('/**'))
        before = order[: order.index('/**')] if '/**' in order else []
        for name in (n for n in before if n in data and ours(n)):
            hidden = sorted(under_all & _keys(data[name]))
            if hidden:
                raise ValueError(
                    f"{file}: {', '.join(hidden)} under '{name}' would lose to the '/**' value"
                    " of this or an earlier file; put them in the robot file's '/**' section"
                    " or under '/**' in a later file"
                )


def launch_setup(context):
    """Build the actions from the evaluated launch arguments."""
    arg = lambda name: LaunchConfiguration(name).perform(context).strip()  # noqa: E731
    defaults = os.path.join(get_package_share_directory(PACKAGE), 'config', SIM_FILE)
    extra = {
        'world_file': arg('world'),
        'scenario_file': arg('scenario'),
        'robot_ns': arg('robot_ns'),
    }
    robot = arg('robot_params') or os.path.join(
        get_package_share_directory(PACKAGE), 'config', ROBOT_FILE
    )
    files = (robot, arg('params_file'))
    check_node_sections(files, dl.node_namespace(context))
    rviz = dl.boolean(arg('rviz'), 'rviz')
    actions = [
        dl.node(
            package=PACKAGE,
            executable=NODE,
            name=NODE,
            output='screen',
            parameters=dl.parameters(
                NODE,
                defaults,
                files,
                extra,
                use_sim_time=arg('use_sim_time'),
                namespace=dl.node_namespace(context),  # the files checked against the full name
            ),
            ros_arguments=['--log-level', arg('log_level') or 'info'],
        )
    ]
    if arg('site'):
        draw_site(resolve(arg('world') or DEFAULT_WORLD, 'worlds'), arg('sites_dir'), arg('site'))
    if rviz:
        actions.append(rviz_node(arg('robot_ns')))
    return actions


def generate_launch_description():
    args = [
        ('params_file', '', 'parameters on top of the package defaults (YAML)'),
        ('robot_params', '', 'robot profile (robot.* parameters); empty: the simulated robot'),
        ('use_sim_time', '', 'empty: from the params files'),
        ('log_level', 'info', 'debug, info, warn, error'),
        ('world', '', 'world file or name in config/worlds; empty: params files (mall_loop)'),
        ('scenario', '', 'scenario file or name in config/scenarios; empty: params files'),
        ('robot_ns', '', 'driver namespace; empty: params files (empty: relative names)'),
        ('site', '', 'draw this site (map, tags, route) from the world when it has no map'),
        ('sites_dir', SITES_DIR, 'where site:= is drawn'),
        ('rviz', 'false', 'RViz with the dharma_rviz layout'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in args]
        + [OpaqueFunction(function=launch_setup)]
    )
