"""Launch the LiDAR-inertial odometry (held by wait_still until still) and its monitor."""

from __future__ import annotations

import os
import re
import shlex
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
import yaml

import dharma_utils.ros.launch as dl
from launch import LaunchDescription

PACKAGE = 'dharma_odometry'
METHODS = ('fast_lio', 'leg_kilo', 'external')  # external: simulator or another estimator
RESPAWN_DELAY_SEC = 3.0
MONITOR = 'odometry_monitor_node'
FAST_LIO = 'fastlio_mapping_node'
GATE = 'odometry_gate'  # the node of wait_still


def config_file(name: str) -> str:
    """Return a file of the package's config directory."""
    return os.path.join(get_package_share_directory(PACKAGE), 'config', name)


def existing(name: str, path: str) -> list[str]:
    """Return [path] for a set file argument that replaces a default; fail when it is missing."""
    path = os.path.expanduser(path.strip())
    if not path:
        return []
    if not os.path.isfile(path):
        raise FileNotFoundError(f'{name}:={path} does not exist')
    return [path]


def flag(arg, name: str) -> bool:
    """Return a boolean launch argument; a word that is not a boolean fails the launch."""
    return dl.boolean(arg(name), name)


def preset(method: str) -> str | None:
    """Return the estimator preset of the method (config/presets/), or None when it has none."""
    path = config_file(os.path.join('presets', f'{method}.yaml'))
    return path if os.path.isfile(path) else None


def needs_imu(method: str) -> bool:
    """Return whether the preset of the method says the estimator initialises from an IMU."""
    path = preset(method)
    if path is None:
        return False
    with open(path) as f:
        facts = (yaml.safe_load(f) or {}).get('preset', {}).get('ros__parameters', {})
    return bool(facts.get('needs_imu', False))


def parameter_files(arg) -> list[str]:
    """Return [defaults, preset?, robot_params?, params_file?, site_config?]; set files exist."""
    files = [arg(name) for name in ('robot_params', 'params_file', 'site_config')]
    files = dl.parameter_files(config_file('odometry_params.yaml'), files)
    extra = preset(arg('method').strip())
    return files[:1] + ([extra] if extra else []) + files[1:]


def gate_prefix(arg, files: list[str]) -> str | None:
    """Return the wait_still launch prefix (also holds every respawn), or None when off."""
    if not flag(arg, 'wait_still'):
        return None
    gate = os.path.join(get_package_prefix(PACKAGE), 'lib', PACKAGE, 'wait_still')
    params = ' '.join(f'--params-file {shlex.quote(f)}' for f in files)
    required = ' --require-imu' if needs_imu(arg('method').strip()) else ''
    return f'{shlex.quote(gate)} {params}{required} --'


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


def estimator(arg, method: str, files: list[str], common: dict, namespace: str) -> list:
    """Return the estimator node of the method (none for external)."""
    # the gate runs at the root namespace: the node's namespace goes to the node only; on Foxy
    # every file becomes a copy for the gate, so its '/**/odometry_gate' sections reach it too
    prefix = gate_prefix(arg, dl.parameters(GATE, files[0], files[1:], namespace=''))
    save_map = flag(arg, 'save_map')
    if method == 'fast_lio':
        tuned = existing('fast_lio_params_file', arg('fast_lio_params_file'))
        return [
            dl.node(
                package='fast_lio',
                executable='fastlio_mapping',
                name=FAST_LIO,
                parameters=dl.parameters(
                    FAST_LIO,
                    (tuned or [config_file('fast_lio.yaml')])[0],
                    [arg('site_config')],
                    {'pcd_save.pcd_save_en': save_map},
                    use_sim_time=arg('use_sim_time'),
                    namespace=namespace,
                ),
                prefix=prefix,
                **common,
            )
        ]
    if method == 'leg_kilo':
        viewer = 'true' if flag(arg, 'leg_kilo_viewer') else 'false'
        path = existing('leg_kilo_config_file', arg('leg_kilo_config_file'))
        config = leg_kilo_config((path or [config_file('leg_kilo.yaml')])[0], backend=save_map)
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
    respawn = flag(arg, 'respawn')
    common = {'output': 'screen', 'respawn': respawn, 'respawn_delay': RESPAWN_DELAY_SEC}
    namespace = dl.node_namespace(context)
    return [
        *estimator(arg, method, files, common, namespace),
        dl.node(
            package=PACKAGE,
            executable='odometry_monitor_node',
            name=MONITOR,
            # the arguments also go under the node's full name: on Foxy only that beats the
            # defaults file's section (dl.node_overrides), which dl.defaults_file keys the same
            parameters=dl.parameters(
                MONITOR,
                files[0],
                files[1:],
                {'leg_odom_topic': arg('leg_odom_topic')},
                use_sim_time=arg('use_sim_time'),
                namespace=namespace,
            ),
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
                default_value=os.environ.get('ODOMETRY', 'external'),
                description='fast_lio | leg_kilo | external (default: $ODOMETRY or external)',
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
