"""Pure bringup helpers (no launch or ROS imports): argument validation and parameter files."""

from __future__ import annotations

import os
import re
import tempfile

import yaml

from dharma_bringup.stack import Options, flag
from dharma_utils.config import ConfigError, build, entries
from dharma_utils.io import valid_name
from dharma_utils.robot import RobotProfile, require_measured

ODOMETRY_METHODS = ('fast_lio', 'leg_kilo', 'external')  # external: simulator, own estimator
NAMESPACE_RE = re.compile(r'^[A-Za-z][A-Za-z0-9_]*(/[A-Za-z][A-Za-z0-9_]*)*$')
# robot_driver: '<package>' or '<package>/<file>.launch.(py|xml|yaml)'
DRIVER_RE = re.compile(
    r'^([A-Za-z][A-Za-z0-9_]*)(?:/([A-Za-z0-9_.-]+\.launch\.(?:py|xml|yaml)))?$'
)
DEFAULT_DRIVER_LAUNCH = 'bringup.launch.py'
WILDCARD = '/**'
ROBOT_PREFIX = 'robot.'
TRUE_WORDS = ('1', 'true', 'yes', 'on')
FALSE_WORDS = ('0', 'false', 'no', 'off')
SIM_BLOCK = 'sim'  # the block of config/bringup.yaml that only sim() reads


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


def resolve_namespace(value: str) -> str:
    """Return the robot driver namespace without slashes around it, e.g. 'robot'."""
    ns = str(value).strip().strip('/') or Options.robot_ns
    if not NAMESPACE_RE.match(ns):
        raise BringupError(f'robot_ns:={value!r} is not a valid ROS namespace')
    return ns


def resolve_odometry(value: str) -> str:
    """Return a valid odometry method (empty: the Options default)."""
    method = str(value).strip().lower() or Options.odometry
    if method not in ODOMETRY_METHODS:
        raise BringupError(f'odometry:={value!r}, use one of {", ".join(ODOMETRY_METHODS)}')
    return method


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


def flatten(values: dict, prefix: str = '') -> dict:
    """Return nested parameters as dotted names: {'a': {'b': 1}} -> {'a.b': 1}."""
    flat = {}
    for key, value in values.items():
        name = f'{prefix}{key}'
        if isinstance(value, dict):
            flat.update(flatten(value, f'{name}.'))
        else:
            flat[name] = value
    return flat


def robot_profile(path: str) -> RobotProfile:
    """Read and validate the robot profile (the robot.* parameters of the '/**' section)."""
    data = load_params(path)
    params = flatten(data.get(WILDCARD, {}).get('ros__parameters', {}))
    values = {k: v for k, v in params.items() if k.startswith(ROBOT_PREFIX)}
    known = {entry.name for entry in entries(RobotProfile, ROBOT_PREFIX)}
    unknown = sorted(set(values) - known)
    if unknown:
        raise BringupError(f'{path}: unknown robot parameters {", ".join(unknown)} (typo?)')
    try:
        profile = build(RobotProfile, values, ROBOT_PREFIX)
    except ConfigError as error:
        raise BringupError(f'{path}: {error}') from error
    missing = require_measured(profile.with_given(k[len(ROBOT_PREFIX) :] for k in values))
    if missing:
        raise BringupError(
            f'{path}: set under "{WILDCARD}" what must be measured on the robot: '
            + ', '.join(missing)
        )
    return profile


def unknown_sections(data: dict, nodes: list[str]) -> list[str]:
    """Return the sections of a parameter file that match no started node (typos)."""
    known = {n.lstrip('/') for n in nodes}
    return [name for name in data if name != WILDCARD and name.lstrip('/') not in known]


def shared_parameters(data: dict) -> list[str]:
    """Return the '/**' parameters of a parameter file other than the robot profile."""
    # Foxy applies a node's own section after '/**' whatever the file order, so there a '/**'
    # value loses against the same parameter in a package's defaults: overrides go under the node.
    params = flatten(data.get(WILDCARD, {}).get('ros__parameters', {}))
    return sorted(k for k in params if not k.startswith(ROBOT_PREFIX))


def merge(base: dict, extra: dict) -> dict:
    """Return base with extra merged in, recursively; extra wins (lists are replaced)."""
    out = dict(base)
    for key, value in extra.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = merge(out[key], value)
        else:
            out[key] = value
    return out


def merge_files(paths: list[str]) -> dict:
    """Merge parameter files in order (later files win, parameter by parameter)."""
    data: dict = {}
    for path in paths:
        if path:
            data = merge(data, load_params(path))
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


def product_defaults(path: str, sim_names, sim_own: dict) -> tuple[dict, dict]:
    """Read a product's config/bringup.yaml -> (argument defaults, its sim: block) as text."""
    if not os.path.isfile(path):
        return {}, {}
    try:
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError) as error:
        raise BringupError(f'{path}: {error}') from error
    if not isinstance(data, dict):
        raise BringupError(f'{path}: expected a mapping of launch arguments')
    data = dict(data)
    block = data.pop(SIM_BLOCK, None) or {}
    if not isinstance(block, dict):
        raise BringupError(f'{path}: "{SIM_BLOCK}" needs a mapping of launch arguments')
    names = [entry.name for entry in entries(Options)]
    sim = _defaults(f'{path} {SIM_BLOCK}:', block, sim_names, sim_own)
    return _defaults(f'{path}:', data, names, {}), sim


def _defaults(where: str, values: dict, names, own: dict) -> dict:
    """Check defaults of the Options fields names (and own: name -> type); return them as text."""
    known = set(names)
    unknown = sorted(set(values) - known - set(own))
    if unknown:
        raise BringupError(f'{where} unknown launch arguments {", ".join(unknown)} (typo?)')
    try:
        build(Options, {k: v for k, v in values.items() if k in known})
    except ConfigError as error:
        raise BringupError(f'{where} {error}') from error
    for name, kind in own.items():
        if name in values and not isinstance(values[name], kind):
            raise BringupError(f'{where} {name}: expected {kind.__name__}')
    return {k: flag(v) if isinstance(v, bool) else str(v) for k, v in values.items()}


def write_params(data: dict, directory: str | None = None) -> str:
    """Write a merged parameter file for this launch; return its path."""
    fd, path = tempfile.mkstemp(prefix='dharma_bringup_', suffix='.yaml', dir=directory)
    with os.fdopen(fd, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)
    return path
