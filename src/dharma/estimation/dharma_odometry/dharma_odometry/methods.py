"""The odometry method registry: one YAML descriptor per estimator, found in the ament index."""

from __future__ import annotations

from dataclasses import dataclass, field
import functools
import os
import re

import yaml

# A package registers descriptors with share/ament_index/resource_index/<RESOURCE_TYPE>/<package>;
# each line of that file is a descriptor or a directory of them, relative to the package share.
RESOURCE_TYPE = 'dharma_odometry_methods'
PACKAGE = 'dharma_odometry'
NAME_RE = re.compile(r'^[a-z][a-z0-9_]*$')  # the file stem: method:=<name>
ROS_NAME_RE = re.compile(r'^[A-Za-z][A-Za-z0-9_]*$')
TOP_KEYS = ('description', 'estimator', 'preset', 'publishes')
ESTIMATOR_KEYS = (
    'package',
    'executable',
    'node',
    'params_file',
    'params_argument',
    'save_map_parameter',
    'remappings',
)
REQUIRED_ESTIMATOR_KEYS = ('package', 'executable', 'node', 'params_file')
# What the estimator publishes, keyed as robot.odometry of the robot file.
PUBLISHES_KEYS = ('topic', 'cloud_topic', 'world_frame', 'body_frame')
WILDCARD = '/**'
PRESET_SECTION = 'preset'


class MethodError(ValueError):
    """A method descriptor is invalid, or a method is not registered."""


@dataclass(frozen=True)
class Estimator:
    """How to start the estimator node of a method."""

    package: str
    executable: str
    node: str
    params_file: str  # absolute
    params_argument: str = ''  # odometry.launch.py argument that replaces params_file
    save_map_parameter: str = ''  # estimator parameter that save_map:= sets
    remappings: tuple = ()  # (from, to) pairs


@dataclass(frozen=True)
class Method:
    """An odometry method: the estimator to start (None: started elsewhere) and its outputs."""

    name: str
    source: str  # the descriptor file
    package: str  # the package that registers it
    share: str  # that package's share directory
    description: str = ''
    estimator: Estimator | None = None
    preset: str = ''  # relative to share ('': none)
    publishes: dict = field(default_factory=dict)

    def preset_path(self) -> str:
        """Return the absolute path of the preset ('' when the method has none)."""
        return os.path.join(self.share, self.preset) if self.preset else ''


def _text(value, where: str) -> str:
    """Return a non-empty string or raise MethodError naming where."""
    if not isinstance(value, str) or not value.strip():
        raise MethodError(f'{where} must be a non-empty string')
    return value.strip()


def _unknown(data: dict, known: tuple, where: str) -> None:
    """Raise MethodError for keys of data that are not known (typo guard)."""
    extra = sorted(str(k) for k in data if k not in known)
    if extra:
        raise MethodError(f'{where}: unknown keys {", ".join(extra)} (known: {", ".join(known)})')


def _path(share: str, value: str) -> str:
    """Return a descriptor path: absolute as is, else relative to the package share."""
    return value if os.path.isabs(value) else os.path.join(share, value)


def _remappings(value, where: str) -> tuple:
    """Return the remappings mapping as sorted (from, to) pairs."""
    if value in (None, {}):
        return ()
    if not isinstance(value, dict):
        raise MethodError(f'{where}.remappings must be a mapping from: to')
    return tuple(
        (_text(k, f'{where}.remappings key'), _text(v, f'{where}.remappings.{k}'))
        for k, v in sorted(value.items())
    )


def _estimator(data, share: str, where: str) -> Estimator | None:
    """Return the estimator section, or None when the method starts nothing."""
    if data is None:
        return None
    if not isinstance(data, dict):
        raise MethodError(f'{where} must be a mapping')
    _unknown(data, ESTIMATOR_KEYS, where)
    missing = [k for k in REQUIRED_ESTIMATOR_KEYS if k not in data]
    if missing:
        raise MethodError(f'{where}: set {", ".join(missing)}')
    values = {k: _text(data[k], f'{where}.{k}') for k in REQUIRED_ESTIMATOR_KEYS}
    for key in ('node', 'params_argument'):
        if data.get(key) and not ROS_NAME_RE.match(str(data[key])):
            raise MethodError(f'{where}.{key} {data[key]!r} is not a valid name')
    return Estimator(
        package=values['package'],
        executable=values['executable'],
        node=values['node'],
        params_file=_path(share, values['params_file']),
        params_argument=str(data.get('params_argument') or '').strip(),
        save_map_parameter=str(data.get('save_map_parameter') or '').strip(),
        remappings=_remappings(data.get('remappings'), where),
    )


def parse(name: str, data, source: str, package: str, share: str) -> Method:
    """Return the Method of a loaded descriptor; raise MethodError naming the file and the gap."""
    where = f'odometry method {name} ({source})'
    if not NAME_RE.match(name):
        raise MethodError(f'{where}: the name must match {NAME_RE.pattern}')
    data = {} if data is None else data
    if not isinstance(data, dict):
        raise MethodError(f'{where}: the file must hold a mapping')
    _unknown(data, TOP_KEYS, where)
    publishes = data.get('publishes') or {}
    if not isinstance(publishes, dict):
        raise MethodError(f'{where}: publishes must be a mapping')
    _unknown(publishes, PUBLISHES_KEYS, f'{where}: publishes')
    preset = data.get('preset') or ''
    if preset and os.path.isabs(str(preset)):
        raise MethodError(f'{where}: preset must be relative to the package share')
    return Method(
        name=name,
        source=source,
        package=package,
        share=share,
        description=str(data.get('description') or '').strip(),
        estimator=_estimator(data.get('estimator'), share, f'{where}: estimator'),
        preset=_text(preset, f'{where}: preset') if preset else '',
        publishes={k: _text(v, f'{where}: publishes.{k}') for k, v in publishes.items()},
    )


def _load_yaml(path: str):
    """Return the content of a YAML file."""
    with open(path) as f:
        return yaml.safe_load(f)


def check(method: Method) -> None:
    """Raise MethodError when a file the method names is missing or its preset disagrees."""
    where = f'odometry method {method.name} ({method.source})'
    if method.estimator is not None and not os.path.isfile(method.estimator.params_file):
        raise MethodError(
            f'{where}: estimator.params_file {method.estimator.params_file} is missing'
        )
    if not method.preset:
        return
    path = method.preset_path()
    if not os.path.isfile(path):
        raise MethodError(f'{where}: preset {path} is missing')
    data = _load_yaml(path) or {}
    facts = data.get(PRESET_SECTION, {}).get('ros__parameters', {})
    node = method.estimator.node if method.estimator is not None else None
    if facts.get('node') is not None and facts.get('node') != node:
        raise MethodError(f'{where}: the preset names node {facts["node"]}, the estimator {node}')
    described = data.get(WILDCARD, {}).get('ros__parameters', {}).get('robot', {})
    described = described.get('odometry', {})
    for key, value in method.publishes.items():
        if key in described and described[key] != value:
            raise MethodError(
                f'{where}: publishes.{key} is {value}, the preset says {described[key]}'
            )


def read(path: str, package: str, share: str) -> Method:
    """Return the checked Method of a descriptor file (the name is the file stem)."""
    name = os.path.splitext(os.path.basename(path))[0]
    try:
        data = _load_yaml(path)
    except (OSError, yaml.YAMLError) as error:
        raise MethodError(f'odometry method {name} ({path}): {error}') from error
    method = parse(name, data, path, package, share)
    check(method)
    return method


def descriptor_files(share: str, entry: str) -> list[str]:
    """Return the descriptor files of a resource line: a file, or the *.yaml of a directory."""
    path = _path(share, entry)
    if os.path.isdir(path):
        return sorted(
            os.path.join(path, f) for f in os.listdir(path) if f.endswith(('.yaml', '.yml'))
        )
    if os.path.isfile(path):
        return [path]
    raise MethodError(f'{RESOURCE_TYPE}: {path} does not exist')


def load(entries) -> dict:
    """Return name -> Method of (package, share, line) entries; a name registered twice fails."""
    found = {}
    for package, share, entry in entries:
        for path in descriptor_files(share, entry):
            method = read(path, package, share)
            if method.name in found:
                raise MethodError(
                    f'odometry method {method.name} is registered twice: '
                    f'{found[method.name].source} and {path}'
                )
            found[method.name] = method
    return dict(sorted(found.items()))


def resource_lines(content: str) -> list[str]:
    """Return the entries of a resource file: one per line, '#' comments and blanks skipped."""
    lines = (line.split('#', 1)[0].strip() for line in content.splitlines())
    return [line for line in lines if line]


def discover() -> dict:
    """Return name -> Method of every package that registers methods in the ament index."""
    # read once per process and AMENT_PREFIX_PATH: the launch and the bringup ask often
    return dict(_discover(os.environ.get('AMENT_PREFIX_PATH', '')))


@functools.lru_cache(maxsize=None)
def _discover(_prefix_path: str) -> dict:
    """Return the registry of the ament index of a prefix path (a failure is not cached)."""
    from ament_index_python.resources import get_resource, get_resources

    entries = []
    for package, prefix in sorted(get_resources(RESOURCE_TYPE).items()):
        content, _ = get_resource(RESOURCE_TYPE, package)
        share = os.path.join(prefix, 'share', package)
        entries += [(package, share, line) for line in resource_lines(content)]
    return load(entries)


def lookup(name: str, methods: dict, what: str = 'method') -> Method:
    """Return the method called name; an unknown one fails with the registered names."""
    if name in methods:
        return methods[name]
    raise MethodError(
        f'{what}:={name!r} is not a registered odometry method; registered: '
        f'{", ".join(methods) or "none"} (a package adds one in the ament index, '
        f'resource type {RESOURCE_TYPE})'
    )
