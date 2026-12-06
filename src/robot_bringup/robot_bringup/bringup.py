"""Pure bringup helpers (no launch or ROS imports): argument validation and parameter files."""

from __future__ import annotations

import os
import re
import tempfile

import yaml

from dharma_utils.config import ConfigError, build
from dharma_utils.io import valid_name
from dharma_utils.robot import RobotProfile, Sensors
from dharma_utils.robot.sensors import known_names
from dharma_utils.robot.sensors import read as read_sensors
from robot_bringup.params import WILDCARD, flatten, merge, node_name, node_sections

DEFAULT_ROBOT_NS = 'robot'
ODOMETRY_METHODS = ('fast_lio', 'leg_kilo', 'external')  # external: simulator, own estimator
NAMESPACE_RE = re.compile(r'^[A-Za-z][A-Za-z0-9_]*(/[A-Za-z][A-Za-z0-9_]*)*$')
# robot_driver: '<package>' or '<package>/<file>.launch.(py|xml|yaml)'
DRIVER_RE = re.compile(
    r'^([A-Za-z][A-Za-z0-9_]*)(?:/([A-Za-z0-9_.-]+\.launch\.(?:py|xml|yaml)))?$'
)
DEFAULT_DRIVER_LAUNCH = 'bringup.launch.py'
ROBOT_PREFIX = 'robot.'
BRINGUP_SECTION = 'bringup'  # launch-only facts of the robot file (no node reads it)
# The bringup section's parameters: the robot's URDF, launch files and executables to start.
BRINGUP_KEYS = {'urdf': str, 'launch': list, 'run': list}
# The body and the brakes: no default fits another robot (docs/guide/Robot-Profile.md).
MEASURED = (
    'robot.base_height',
    'robot.footprint.front',
    'robot.footprint.rear',
    'robot.footprint.half_width',
    'robot.limits.max_vx',
    'robot.limits.max_vy',
    'robot.limits.max_wz',
    'robot.limits.max_accel',
    'robot.limits.max_decel',
    'robot.limits.max_yaw_accel',
    'robot.limits.reaction_time',
)


class BringupError(ValueError):
    """A launch argument or a parameter file is invalid."""


def truthy(value) -> bool:
    """Interpret a launch argument as a bool."""
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def resolve_namespace(value: str, described: str = DEFAULT_ROBOT_NS) -> str:
    """Return the driver namespace without slashes: the argument, else the robot file's."""
    ns = str(value).strip().strip('/')
    if not ns:  # robot.driver.namespace; empty: none
        ns = str(described).strip().strip('/')
        if ns and not NAMESPACE_RE.match(ns):
            raise BringupError(
                f'robot.driver.namespace {described!r} is not a valid ROS namespace'
            )
        return ns
    if not NAMESPACE_RE.match(ns):
        raise BringupError(f'robot_ns:={value!r} is not a valid ROS namespace')
    return ns


def resolve_odometry(value: str, described: str | None = None) -> str:
    """Return the odometry method: the argument, else robot.odometry.method ('': external)."""
    # described None: the robot file sets no method (written before it could), fast_lio as before
    method = str(value).strip().lower()
    if not method and described is not None:
        method = str(described).strip().lower() or 'external'
        if method not in ODOMETRY_METHODS:
            raise BringupError(
                f'robot.odometry.method {described!r}, use one of {", ".join(ODOMETRY_METHODS)}'
            )
    method = method or ODOMETRY_METHODS[0]
    if method not in ODOMETRY_METHODS:
        raise BringupError(f'odometry:={value!r}, use one of {", ".join(ODOMETRY_METHODS)}')
    return method


def described_method(path: str) -> str | None:
    """Return robot.odometry.method of a robot file; None when the file does not set it."""
    params = flatten(load_params(path).get(WILDCARD, {}).get('ros__parameters', {}))
    return params.get(f'{ROBOT_PREFIX}odometry.method')


def resolve_detector(value: str) -> str:
    """Return the tag detector: apriltag or aruco."""
    detector = (value or 'apriltag').strip().lower()
    if detector not in ('apriltag', 'aruco'):
        raise BringupError(f'fiducials_detector: {value!r}, use apriltag or aruco')
    return detector


def resolve_site(value: str) -> str:
    """Return a site name, or '' for the one in the parameter files (or the last one)."""
    site = str(value).strip()
    if site and not valid_name(site):
        raise BringupError(f'site:={value!r}, use 1-48 of a-z, 0-9, _ and -')
    return site


def resolve_driver(value: str) -> tuple[str, str] | None:
    """Parse robot_driver '<package>[/<file>.launch.py]' -> (package, file); None when empty."""
    text = str(value).strip()
    if not text:
        return None
    match = DRIVER_RE.match(text)
    if not match:
        raise BringupError(
            f"robot_driver:={value!r}, use '<package>' or '<package>/<file>.launch.py'"
        )
    return match.group(1), match.group(2) or DEFAULT_DRIVER_LAUNCH


def existing_file(name: str, path: str) -> str:
    """Return the expanded path of a set file argument, '' when empty; fail when missing."""
    path = os.path.expanduser(str(path).strip())
    if path and not os.path.isfile(path):
        raise BringupError(f'{name}:={path} does not exist')
    return path


def load_params(path: str) -> dict:
    """Read a ROS 2 parameter file: {node or '/**': {'ros__parameters': {...}}}."""
    try:
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError) as error:
        raise BringupError(f'{path}: {error}') from error
    if not isinstance(data, dict):
        raise BringupError(f'{path}: expected a mapping of node names')
    for name, section in data.items():
        if not isinstance(section, dict) or not isinstance(section.get('ros__parameters'), dict):
            raise BringupError(f'{path}: "{name}" needs a ros__parameters mapping')
    return data


def robot_description(path: str) -> tuple[RobotProfile, Sensors]:
    """Read and validate the robot file: the profile and the sensors of its '/**' section."""
    data = load_params(path)
    others = sorted(set(data) - {WILDCARD, BRINGUP_SECTION})
    if others:
        raise BringupError(
            f'{path}: sections {", ".join(others)}: a robot file holds "{WILDCARD}" and '
            f'"{BRINGUP_SECTION}" only (node overrides go into the stack file)'
        )
    params = flatten(data.get(WILDCARD, {}).get('ros__parameters', {}))
    values = {k: v for k, v in params.items() if k.startswith(ROBOT_PREFIX)}
    unknown = sorted(set(values) - known_names(values, ROBOT_PREFIX))
    if unknown:
        raise BringupError(f'{path}: unknown robot parameters {", ".join(unknown)} (typo?)')
    try:
        profile = build(RobotProfile, values, ROBOT_PREFIX)
        sensors = read_sensors(values, ROBOT_PREFIX)
    except ConfigError as error:
        raise BringupError(f'{path}: {error}') from error
    check_bringup_section(path, data)
    missing = [name for name in MEASURED if name not in values]
    if missing:
        raise BringupError(
            f'{path}: set under "{WILDCARD}" what must be measured on the robot: '
            + ', '.join(missing)
        )
    return profile, sensors


def check_bringup_section(path: str, data: dict) -> None:
    """Raise BringupError for a parameter of the 'bringup' section that is unknown or mistyped."""
    section = data.get(BRINGUP_SECTION, {}).get('ros__parameters', {})
    for key, value in section.items():
        kind = BRINGUP_KEYS.get(key)
        name = f'{BRINGUP_SECTION}.{key}'
        if kind is None:
            raise BringupError(
                f'{path}: unknown parameter {name}, use {", ".join(BRINGUP_KEYS)} (typo?)'
            )
        if not isinstance(value, kind) or (
            kind is list and not all(isinstance(item, str) for item in value)
        ):
            wanted = 'a string' if kind is str else 'a list of strings'
            raise BringupError(f'{path}: {name} must be {wanted}, not {value!r}')


def unused_bringup(data: dict) -> list[str]:
    """Return the set parameters of the robot file's 'bringup' section (no launch reads them)."""
    section = data.get(BRINGUP_SECTION, {}).get('ros__parameters', {})
    return sorted(k for k, v in section.items() if (any(v) if isinstance(v, list) else v))


def description_conflicts(profile: RobotProfile, robot_ns: str, odometry: str | None) -> list[str]:
    """Return where the robot file's driver or odometry method differ from what the launch uses."""
    # A robot_ns argument replaces the file's namespace (relative driver topics move with it);
    # the launch still acts on odometry (None: not compared, the simulator's own).
    found = []
    namespace = profile.driver.namespace.strip('/')
    if namespace != robot_ns:
        found.append(
            f'the robot file says robot.driver.namespace "{namespace}", '
            f'the launch uses robot_ns:={robot_ns}'
        )
    if profile.driver.cmd_vel_type != 'twist':
        found.append(
            f'the robot file says robot.driver.cmd_vel_type "{profile.driver.cmd_vel_type}", '
            'the mux publishes twist'
        )
    method = profile.odometry.method
    if odometry is not None and (method or 'external') != odometry:
        found.append(
            f'the robot file says robot.odometry.method "{method}", '
            f'the launch uses odometry:={odometry}'
        )
    return found


def unknown_sections(data: dict, nodes: list[str]) -> list[str]:
    """Return the sections of a parameter file that match no started node (typos)."""
    known = {node_name(n) for n in nodes}
    return [name for name in data if name != WILDCARD and node_name(name) not in known]


def shared_parameters(data: dict) -> list[str]:
    """Return the '/**' parameters of a parameter file other than the robot profile."""
    # Foxy applies a node's own section after '/**' whatever the file order, so there a '/**'
    # value loses against the same parameter in a package's defaults: overrides go under the node.
    params = flatten(data.get(WILDCARD, {}).get('ros__parameters', {}))
    return sorted(k for k in params if not k.startswith(ROBOT_PREFIX))


def merge_files(paths: list[str]) -> dict:
    """Merge parameter files in order (later files win, parameter by parameter)."""
    data: dict = {}
    for path in paths:
        if path:
            data = merge(data, node_sections(load_params(path)))
    return data


def with_expected_nodes(data: dict, node: str, expected: list[str]) -> dict:
    """Add the started nodes to `nodes.expected` of the health monitor (keeps listed ones)."""
    params = data.get(node, {}).get('ros__parameters', {})
    listed = params.get('nodes', {}).get('expected', [])
    names = sorted({*(n for n in listed if n), *expected})
    return merge(data, {node: {'ros__parameters': {'nodes': {'expected': names}}}})


def sensor_topics(data: dict, node: str) -> list | None:
    """Return `sensors.topics` of the health monitor in data; None when no file sets it."""
    return data.get(node, {}).get('ros__parameters', {}).get('sensors', {}).get('topics')


def with_sensor_topic(data: dict, node: str, entry: str, defaults=()) -> dict:
    """Append a `sensors.topics` entry unless its topic is listed (unset: start from defaults)."""
    # The written list replaces the package's own one, so an unset list starts from its defaults.
    listed = sensor_topics(data, node)
    listed = list(defaults if listed is None else listed)
    topic = entry.partition(':')[0]
    if any(t.partition(':')[0] == topic for t in listed):
        return data
    return merge(data, {node: {'ros__parameters': {'sensors': {'topics': [*listed, entry]}}}})


def with_sites_dir(data: dict, node: str, sites_dir: str) -> dict:
    """Give the route loader the sites directory of the launch (nothing when empty)."""
    if not sites_dir:
        return data
    return merge(data, {node: {'ros__parameters': {'sites_dir': sites_dir}}})


def write_params(data: dict, directory: str | None = None) -> str:
    """Write a merged parameter file for this launch; return its path."""
    fd, path = tempfile.mkstemp(prefix='robot_bringup_', suffix='.yaml', dir=directory)
    with os.fdopen(fd, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)
    return path
