"""Launch the LiDAR-inertial odometry (held by wait_still until still) and its monitor."""

from __future__ import annotations

import os
import shlex

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction
from launch.events import matches_action
from launch.events.process import ShutdownProcess
from launch.substitutions import LaunchConfiguration
import yaml

from dharma_odometry import methods as registry
from dharma_odometry.core.still import REFUSED
import dharma_utils.ros.launch as dl

PACKAGE = 'dharma_odometry'
DEFAULT_METHOD = 'external'  # a simulator or another estimator publishes
DROPPED = {'leg_kilo': 'Leg-KILO was dropped: start it yourself and use method:=external'}
RESPAWN_DELAY_SEC = 3.0
MONITOR = 'odometry_monitor_node'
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


def methods() -> dict:
    """Return the registered odometry methods (name -> dharma_odometry.methods.Method)."""
    return registry.discover()


def selected(method: str) -> registry.Method:
    """Return the registered method; a dropped or unknown one fails with what to do instead."""
    found = methods()
    if method in DROPPED and method not in found:
        raise ValueError(f'method:={method}: {DROPPED[method]}')
    return registry.lookup(method, found)


def preset(method: str) -> str | None:
    """Return the estimator preset of the method, or None when it has none."""
    return selected(method).preset_path() or None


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


def stop_respawn_when_refused(event, _context):
    """Keep a start the gate refused (exit 78) from respawning: it would refuse on every try."""
    if event.returncode != REFUSED:
        return None
    return [
        LogInfo(msg='odometry gate refused the start: the estimator is not respawned'),
        EmitEvent(event=ShutdownProcess(process_matcher=matches_action(event.action))),
    ]


def estimator(arg, method: str, files: list[str], common: dict, namespace: str) -> list:
    """Return the estimator node the method's descriptor names (none for external)."""
    # the gate runs at the root namespace: the node's namespace goes to the node only; on Foxy
    # every file becomes a copy for the gate, so its '/**/odometry_gate' sections reach it too
    prefix = gate_prefix(arg, dl.parameters(GATE, files[0], files[1:], namespace=''))
    save_map = flag(arg, 'save_map')
    spec = selected(method).estimator
    if spec is None:
        return []  # external: the odometry and its frames come from elsewhere
    name = spec.params_argument
    tuned = existing(name, arg(name)) if name else []
    overrides = {spec.save_map_parameter: save_map} if spec.save_map_parameter else {}
    extra = {'remappings': list(spec.remappings)} if spec.remappings else {}
    if prefix is not None:
        extra['on_exit'] = stop_respawn_when_refused  # the respawn delay leaves it time
    return [
        dl.node(
            package=spec.package,
            executable=spec.executable,
            name=spec.node,
            parameters=dl.parameters(
                spec.node,
                (tuned or [spec.params_file])[0],
                [arg('site_config')],
                overrides,
                use_sim_time=arg('use_sim_time'),
                namespace=namespace,
            ),
            prefix=prefix,
            **extra,
            **common,
        )
    ]


def launch_setup(context):
    """Build the estimator and the monitor for the selected method."""

    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    method = arg('method').strip()
    selected(method)  # a dropped or unknown method fails before anything is built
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


def params_arguments(found: dict) -> list:
    """Return an argument per estimator parameter file argument the descriptors name."""
    names = {}
    for method in found.values():
        if method.estimator is not None and method.estimator.params_argument:
            names.setdefault(method.estimator.params_argument, []).append(method.name)
    return [
        DeclareLaunchArgument(
            name,
            default_value='',
            description=f'{", ".join(users)}: replaces params_file of the method (empty: keep it)',
        )
        for name, users in sorted(names.items())
    ]


def generate_launch_description():
    """Declare the arguments; the nodes are built when the launch runs."""
    found = methods()
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'method',
                default_value=os.environ.get('ODOMETRY', DEFAULT_METHOD),
                description=f'{" | ".join(found)} (default: $ODOMETRY or {DEFAULT_METHOD})',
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
                description='teach: keep the estimator map (FAST-LIO: PCD); RAM grows',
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
            *params_arguments(found),
            OpaqueFunction(function=launch_setup),
        ]
    )
