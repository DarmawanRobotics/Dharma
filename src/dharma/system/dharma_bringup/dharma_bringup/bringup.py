"""Pure bringup helpers (no launch or ROS imports): argument validation and parameter files."""

from __future__ import annotations

import os
import re
import tempfile

import yaml

from dharma_bringup.params import WILDCARD, flatten, merge, node_name, node_sections
from dharma_bringup.stack import Options
from dharma_utils.config import ConfigError, build, entries
from dharma_utils.io import valid_name
from dharma_utils.robot import RobotProfile, Sensors, require_measured
from dharma_utils.robot.sensors import known_names
from dharma_utils.robot.sensors import read as read_sensors

ODOMETRY_METHODS = ('fast_lio', 'external')  # external: simulator, own estimator
# method -> why it is gone: the launch names it instead of listing the methods
DROPPED_METHODS = {'leg_kilo': 'Leg-KILO was dropped: start it yourself and use external'}
NAMESPACE_RE = re.compile(r'^[A-Za-z][A-Za-z0-9_]*(/[A-Za-z][A-Za-z0-9_]*)*$')
# robot_driver: '<package>' or '<package>/<file>.launch.(py|xml|yaml)'
DRIVER_RE = re.compile(
    r'^([A-Za-z][A-Za-z0-9_]*)(?:/([A-Za-z0-9_.-]+\.launch\.(?:py|xml|yaml)))?$'
)
DEFAULT_DRIVER_LAUNCH = 'bringup.launch.py'
ROBOT_PREFIX = 'robot.'
BRINGUP_SECTION = 'bringup'  # launch-only facts of the robot file (no node reads it)
# The bringup section's parameters: launch files and executables to start.
BRINGUP_KEYS = {'launch': list, 'run': list}
# key -> why it is gone: a set one stops the launch, naming it
DROPPED_BRINGUP_KEYS = {
    'urdf': 'the robot or its vendor publishes the robot model (robot_description, TF)',
}
TRUE_WORDS = ('1', 'true', 'yes', 'on')
FALSE_WORDS = ('0', 'false', 'no', 'off')


class BringupError(ValueError):
    """A launch argument or a parameter file is invalid."""


def truthy(value) -> bool:
    """Interpret a launch argument as a bool."""
    return str(value).strip().lower() in TRUE_WORDS


def resolve_flag(name: str, value: str) -> bool:
    """Return the bool of a flag argument (empty: its default); an unknown word is an error."""
    word = str(value).strip().lower()
    if not word:
        return next(e.default for e in entries(Options) if e.name == name)
    if word not in (*TRUE_WORDS, *FALSE_WORDS):
        raise BringupError(f'{name}:={value!r}, use true or false')
    return word in TRUE_WORDS


def resolve_namespace(value: str, described: str) -> str:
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


def resolve_stack_ns(value: str) -> str:
    """Return the stack namespace without slashes ('': the root)."""
    ns = str(value).strip().strip('/')
    if ns and not NAMESPACE_RE.match(ns):
        raise BringupError(f'stack_ns:={value!r} is not a valid ROS namespace')
    return ns


def resolve_odometry(value: str, described: str | None = None) -> str:
    """Return the odometry method: the argument, else robot.odometry.method ('': external)."""
    # described None: the robot file sets no method (written before it could), fast_lio as before
    method = str(value).strip().lower()
    if not method and described is not None:
        method = str(described).strip().lower() or 'external'
        if method in DROPPED_METHODS:
            raise BringupError(f'robot.odometry.method {described!r}: {DROPPED_METHODS[method]}')
        if method not in ODOMETRY_METHODS:
            raise BringupError(
                f'robot.odometry.method {described!r}, use one of {", ".join(ODOMETRY_METHODS)}'
            )
    method = method or ODOMETRY_METHODS[0]
    if method in DROPPED_METHODS:
        raise BringupError(f'odometry:={value!r}: {DROPPED_METHODS[method]}')
    if method not in ODOMETRY_METHODS:
        raise BringupError(f'odometry:={value!r}, use one of {", ".join(ODOMETRY_METHODS)}')
    return method


def described_method(path: str) -> str | None:
    """Return robot.odometry.method of a robot file; None when the file does not set it."""
    params = flatten(load_params(path).get(WILDCARD, {}).get('ros__parameters', {}))
    return params.get(f'{ROBOT_PREFIX}odometry.method')


def resolve_choice(name: str, value: str) -> str:
    """Return one of the choices of the Options field name (empty: its default)."""
    entry = next(e for e in entries(Options) if e.name == name)
    choice = str(value).strip().lower() or entry.default
    if choice not in entry.spec.choices:
        raise BringupError(f'{name}:={value!r}, use one of {", ".join(entry.spec.choices)}')
    return choice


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


def robot_profile(path: str) -> RobotProfile:
    """Return the validated robot profile of a robot file (robot_description without sensors)."""
    return robot_description(path)[0]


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
    if len(sensors.lidars) > 1:  # the stack reads one LiDAR topic
        names = ', '.join(name for name, _ in sensors.lidars)
        raise BringupError(
            f'{path}: {ROBOT_PREFIX}sensors.lidars [{names}]: the stack reads one LiDAR; merge '
            'the clouds into one topic on the robot side (driver or vendor) and describe that'
        )
    check_bringup_section(path, data)
    missing = require_measured(profile.with_given(k[len(ROBOT_PREFIX) :] for k in values))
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
        if key in DROPPED_BRINGUP_KEYS:
            why = DROPPED_BRINGUP_KEYS[key]
            raise BringupError(f'{path}: {name} was dropped: {why}; remove it')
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
    # odometry None: not compared (the simulator is the odometry).
    found = []
    namespace = profile.driver.namespace.strip('/')
    if namespace != robot_ns:
        found.append(
            f'the robot file says robot.driver.namespace "{namespace}", '
            f'the launch uses robot_ns:={robot_ns}'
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


def write_params(data: dict, directory: str | None = None) -> str:
    """Write a merged parameter file for this launch; return its path."""
    fd, path = tempfile.mkstemp(prefix='dharma_bringup_', suffix='.yaml', dir=directory)
    with os.fdopen(fd, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)
    return path
