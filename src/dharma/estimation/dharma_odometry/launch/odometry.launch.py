"""Launch the LiDAR-inertial odometry (held by wait_still until still) and its monitor."""

from __future__ import annotations

import os
import re
import shlex
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

import dharma_utils.ros.launch as dl
from launch import LaunchDescription

PACKAGE = 'dharma_odometry'
METHODS = ('fast_lio', 'leg_kilo', 'external')  # external: simulator or another estimator
RESPAWN_DELAY_SEC = 3.0
MONITOR = 'odometry_monitor_node'
FAST_LIO = 'fastlio_mapping_node'


def truthy(value: str) -> bool:
    """Interpret a launch argument as a bool."""
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def config_file(name: str) -> str:
    """Return a file of the package's config directory."""
    return os.path.join(get_package_share_directory(PACKAGE), 'config', name)


def existing(name: str, path: str) -> list[str]:
    """Return [path] for a set file argument, [] for an empty one; fail when it is missing."""
    path = os.path.expanduser(path.strip())
    if not path:
        return []
    if not os.path.isfile(path):
        raise FileNotFoundError(f'{name}:={path} does not exist')
    return [path]


def parameter_files(arg) -> list[str]:
    """Return [defaults, robot_params?, params_file?, site_config?]; set files must exist."""
    files = [config_file('odometry_params.yaml')]
    for name in ('robot_params', 'params_file', 'site_config'):
        files += [f for f in existing(name, arg(name)) if f not in files]
    return files


def sim_time(arg) -> dict:
    """Return {'use_sim_time': ...} when the argument is set."""
    value = arg('use_sim_time').strip()
    return {'use_sim_time': truthy(value)} if value else {}


def overrides(arg) -> dict:
    """Return the monitor's non-empty launch argument overrides (empty ones override nothing)."""
    values = sim_time(arg)
    if arg('leg_odom_topic').strip():
        values['leg_odom_topic'] = arg('leg_odom_topic').strip()
    return values


def gate_prefix(arg, files: list[str]) -> str | None:
    """Return the wait_still launch prefix (also holds every respawn), or None when off."""
    if not truthy(arg('wait_still')):
        return None
    gate = os.path.join(get_package_prefix(PACKAGE), 'lib', PACKAGE, 'wait_still')
    params = ' '.join(f'--params-file {shlex.quote(f)}' for f in files)
    return f'{shlex.quote(gate)} {params} --'


def leg_kilo_config(path: str, backend: bool) -> str:
    """Copy the Leg-KILO yaml with backend_enable set (it takes no parameter overrides)."""
    with open(path) as f:
        text = f.read()
    line = f'backend_enable: {"true" if backend else "false"}'
    text, n = re.subn(r'(?m)^backend_enable:.*$', line, text)
    if n == 0:
        text += f'\n{line}\n'
    fd, out = tempfile.mkstemp(prefix='dharma_leg_kilo_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        f.write(text)
    return out


def estimator(arg, method: str, files: list[str], common: dict) -> list:
    """Return the estimator node of the method (none for external)."""
    prefix = gate_prefix(arg, files)
    save_map = truthy(arg('save_map'))
    if method == 'fast_lio':
        params = existing('fast_lio_params_file', arg('fast_lio_params_file')) or [
            config_file('fast_lio.yaml')
        ]
        site = existing('site_config', arg('site_config'))
        extra = {'pcd_save.pcd_save_en': save_map, **sim_time(arg)}
        return [
            dl.node(
                package='fast_lio',
                executable='fastlio_mapping',
                name=FAST_LIO,
                parameters=[*params, *site, *dl.node_overrides(FAST_LIO, extra)],
                prefix=prefix,
                **common,
            )
        ]
    if method == 'leg_kilo':
        path = existing('leg_kilo_config_file', arg('leg_kilo_config_file'))
        config = leg_kilo_config((path or [config_file('leg_kilo.yaml')])[0], backend=save_map)
        viewer = 'true' if truthy(arg('leg_kilo_viewer')) else 'false'
        return [
            dl.node(
                package='legkilo',
                executable='legkilo_node',
                arguments=['--config_file', config, f'--viewer={viewer}'],
                prefix=prefix,
                **common,
            )
        ]
    return []  # external: /Odometry and camera_init -> body come from elsewhere


def launch_setup(context):
    """Build the estimator and the monitor for the selected method."""

    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    method = arg('method').strip()
    if method not in METHODS:
        raise ValueError(f'method:={method!r}, choose one of {METHODS}')
    files = parameter_files(arg)
    respawn = truthy(arg('respawn'))
    common = {'output': 'screen', 'respawn': respawn, 'respawn_delay': RESPAWN_DELAY_SEC}
    return [
        *estimator(arg, method, files, common),
        dl.node(
            package=PACKAGE,
            executable='odometry_monitor_node',
            name=MONITOR,
            # also under the node's name: on Foxy only that beats the defaults file's section
            parameters=[*files, *dl.node_overrides(MONITOR, overrides(arg))],
            ros_arguments=['--log-level', arg('log_level')],
            output='screen',
            respawn=True,
            respawn_delay=1.0,
        ),
    ]


def generate_launch_description():
    """Declare the arguments; the nodes are built when the launch runs."""
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'method',
                default_value=os.environ.get('ODOMETRY', 'fast_lio'),
                description='fast_lio | leg_kilo | external (default: $ODOMETRY or fast_lio)',
            ),
            DeclareLaunchArgument(
                'params_file', default_value='', description='parameters on top of the defaults'
            ),
            DeclareLaunchArgument(
                'robot_params', default_value='', description='robot profile (robot.* params)'
            ),
            DeclareLaunchArgument(
                'site_config',
                default_value='',
                description='site parameters on top (estimator, gate, monitor); must exist if set',
            ),
            DeclareLaunchArgument('use_sim_time', default_value=''),
            DeclareLaunchArgument('log_level', default_value='info'),
            DeclareLaunchArgument(
                'save_map',
                default_value='false',
                description='teach: keep the map (FAST-LIO PCD / Leg-KILO backend); RAM grows',
            ),
            DeclareLaunchArgument(
                'wait_still',
                default_value='true',
                description='hold the estimator (also every respawn) until the IMU is still',
            ),
            DeclareLaunchArgument(
                'respawn', default_value='true', description='respawn a crashed estimator'
            ),
            DeclareLaunchArgument(
                'leg_odom_topic',
                default_value='',
                description='robot odometry for the speed test; empty: from the params files',
            ),
            DeclareLaunchArgument(
                'fast_lio_params_file', default_value='', description='empty: config/fast_lio.yaml'
            ),
            DeclareLaunchArgument(
                'leg_kilo_config_file', default_value='', description='empty: config/leg_kilo.yaml'
            ),
            DeclareLaunchArgument(
                'leg_kilo_viewer',
                default_value='false',
                description='open the Leg-KILO Iridescence viewer (needs a display)',
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
