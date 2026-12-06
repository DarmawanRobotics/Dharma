"""Launch helpers that work on Foxy, Humble and Jazzy (launch files never branch on the distro)."""

from __future__ import annotations

import inspect
import os
import tempfile

from launch import Substitution
from launch.actions import GroupAction
from launch_ros.actions import Node
import yaml


def _accepts(cls: type, name: str) -> bool:
    """Return True when cls or one of its bases takes the keyword argument name."""
    for base in cls.__mro__:
        init = vars(base).get('__init__')
        if init is not None and name in inspect.signature(init).parameters:
            return True
    return False


TRUE_WORDS = ('true', '1', 'yes', 'on')
FALSE_WORDS = ('false', '0', 'no', 'off', '')  # an empty launch argument is off
RESPAWN = _accepts(Node, 'respawn')
"""Processes can be respawned after a crash (Galactic+; on Foxy a crashed node stays down)."""
ROS_ARGUMENTS = _accepts(Node, 'ros_arguments')
FORWARDING = _accepts(GroupAction, 'forwarding')


def _wildcard_sections(distro: str, respawn: bool) -> bool:
    """Return True when rcl matches '/**/<node>': by distro name, else by the launch features."""
    # rcl reads the file only when a node starts, so the match itself cannot be probed here;
    # without ROS_DISTRO (systemd, cron) launch_ros' respawn (Galactic+) stands in for it
    if distro:
        return distro not in ('dashing', 'eloquent', 'foxy')
    return respawn


WILDCARD_SECTIONS = _wildcard_sections(os.environ.get('ROS_DISTRO', '').strip(), RESPAWN)
"""A '/**/<node>' section reaches the node (Galactic+; Foxy matches '/**' or the full name)."""
WILDCARD = '/**/'


def node(
    *,
    respawn=False,
    respawn_delay: float | None = None,
    ros_arguments: list | None = None,
    arguments: list | None = None,
    **kwargs,
) -> Node:
    """Return a launch_ros Node; respawn and ros_arguments applied the way the distro can."""
    arguments = list(arguments or [])
    if ros_arguments:
        if ROS_ARGUMENTS:
            kwargs['ros_arguments'] = list(ros_arguments)
        else:
            arguments += ['--ros-args', *ros_arguments]
    if RESPAWN and respawn is not False:
        kwargs['respawn'] = respawn  # a bool or a substitution
        if respawn_delay is not None:
            kwargs['respawn_delay'] = float(respawn_delay)
    return Node(arguments=arguments or None, **kwargs)


def group(actions: list, *, scoped: bool = True, forwarding: bool = True) -> GroupAction:
    """Return a GroupAction; forwarding=False only where supported (Humble+)."""
    if FORWARDING:
        return GroupAction(actions, scoped=scoped, forwarding=forwarding)  # foxy: ok
    return GroupAction(actions, scoped=scoped)


def boolean(value, name: str = 'launch argument') -> bool:
    """Return a launch argument as a bool: true / 1 / yes / on or false / 0 / no / off."""
    word = str(value).strip().lower()
    if word in TRUE_WORDS:
        return True
    if word in FALSE_WORDS:
        return False
    raise ValueError(f'{name}: {value!r} is not a boolean, use true or false')


def sim_time(value) -> dict:
    """Return {'use_sim_time': bool} for a set argument, {} for an empty one (the files decide)."""
    return {'use_sim_time': boolean(value, 'use_sim_time')} if str(value).strip() else {}


def parameter_files(defaults: str, files=()) -> list:
    """Return [defaults, *files] without the empty and repeated ones; a set file must exist."""
    found = [defaults]
    for path in (os.path.expanduser(str(f).strip()) for f in files):
        if not path or path in found:
            continue
        if not os.path.isfile(path):
            raise FileNotFoundError(f'parameter file {path} does not exist')
        found.append(path)
    return found


def parameters(
    node: str,
    defaults: str,
    files=(),
    overrides: dict | None = None,
    *,
    use_sim_time='',
    namespace: str | None = None,
) -> list:
    """Return a node's parameters: defaults, the set files, then the launch arguments."""
    values = {name: _stripped(value) for name, value in (overrides or {}).items()}
    # an empty argument overrides nothing: the files keep their value
    values = {name: value for name, value in values.items() if value not in (None, '')}
    values.update(sim_time(use_sim_time))
    # every file is rewritten in place in the list, so a later file still wins over an earlier
    found = [_file(f, node, namespace) for f in parameter_files(defaults, files)]
    if namespace is None:
        return found + node_overrides(node, values)
    return found + node_overrides(full_name(node, namespace), values)


def full_name(node: str, namespace: str = '') -> str:
    """Return the fully qualified name of node in namespace ('' or '/' is the root)."""
    namespace = namespace.strip().strip('/')
    return f'/{namespace}/{node}' if namespace else f'/{node}'


def node_namespace(context, namespace: str = '') -> str:
    """Return the namespace a node gets: its own if absolute, else under the pushed one."""
    namespace = namespace.strip()
    if namespace.startswith('/'):
        return namespace.rstrip('/')
    pushed = str(context.launch_configurations.get('ros_namespace', '') or '').strip('/')
    joined = '/'.join(part for part in (pushed, namespace.strip('/')) if part)
    return f'/{joined}' if joined else ''


def defaults_file(path: str, namespace: str = '') -> str:
    """Return a parameter file, or on Foxy a copy that names each '/**/<node>' section in full."""
    if WILDCARD_SECTIONS:
        return path
    data = _sections_of(path)
    if not any(key.startswith(WILDCARD) for key in data):
        return path
    return _written(_named(data, path, namespace), path)


def _file(path: str, node: str, namespace: str | None):
    """Return a parameters entry for path: as it is, its Foxy copy, or one written at launch."""
    if WILDCARD_SECTIONS:
        return path
    if namespace is not None:
        return _node_file(path, node, namespace)
    if not any(key == ALL or key.startswith(WILDCARD) for key in _sections_of(path)):
        return path
    # without namespace= only the launch context knows the namespace (PushRosNamespace)
    return _NodeFile(path, node)


class _NodeFile(Substitution):
    """A parameter file that Foxy gets as a copy named after the node when the node starts."""

    def __init__(self, path: str, node: str) -> None:
        super().__init__()
        self.path = path
        self.node = node

    def describe(self) -> str:
        """Return the file and the node, for launch's own messages."""
        return f'_NodeFile({self.path!r}, {self.node!r})'

    def perform(self, context) -> str:
        """Return the copy for the namespace the launch context pushes, at the root without one."""
        return _node_file(self.path, self.node, node_namespace(context))


def _node_file(path: str, node: str, namespace: str) -> str:
    """Return defaults_file(path, namespace); on Foxy with '/**' also under the node's name."""
    if WILDCARD_SECTIONS:
        return path
    data = _sections_of(path)
    if ALL not in data:
        return defaults_file(path, namespace)
    # Foxy puts a node's own section over '/**' whatever the file order, so each file speaks
    # to the node under its full name: the later file then wins, as from Galactic on.
    # The file's own section for the node wins over its '/**', as on every distro.
    # '/**' stays too: a node namespaced another way (its own namespace=, a remap) still gets it.
    sections = _named(data, path, namespace)
    name = full_name(node, namespace)
    plain = sections.pop(ALL)
    return _written({ALL: plain, name: _merged(plain, sections.pop(name, None)), **sections}, path)


ALL = '/**'


def _sections_of(path: str) -> dict:
    with open(path) as f:
        return {str(key): section for key, section in (yaml.safe_load(f) or {}).items()}


def _named(data: dict, path: str, namespace: str) -> dict:
    """Return the sections with each '/**/<node>' key named in full under namespace."""
    sections = {}
    names = {}
    for key, section in data.items():
        name = full_name(key[len(WILDCARD) :], namespace) if key.startswith(WILDCARD) else key
        if name in names:
            raise ValueError(f'{path}: {names[name]!r} and {key!r} both name {name}')
        names[name] = key
        sections[name] = section
    return sections


def _merged(base, over):
    """Return over laid on base, dict by dict (a parameter of over wins)."""
    if not isinstance(base, dict) or not isinstance(over, dict):
        return base if over is None else over
    merged = dict(base)
    for key, value in over.items():
        merged[key] = _merged(base.get(key), value)
    return merged


class _NoAliases(yaml.SafeDumper):
    """A YAML dumper that writes a shared section out in full (rcl refuses YAML aliases)."""

    def ignore_aliases(self, data) -> bool:
        return True


def _written(sections: dict, path: str) -> str:
    stem = os.path.splitext(os.path.basename(path))[0]
    with tempfile.NamedTemporaryFile('w', prefix=f'{stem}_', suffix='.yaml', delete=False) as f:
        yaml.dump(sections, f, Dumper=_NoAliases, sort_keys=False)
    return f.name


def _stripped(value):
    return value.strip() if isinstance(value, str) else value


def node_overrides(node: str, values: dict) -> list:
    """Return the parameters entries that apply values over node's package defaults."""
    if not values:
        return []
    # Foxy applies a node's own section over '/**' whatever the file order, so the values also
    # go into a file under the node's name; the dict stays for a node pushed into a namespace.
    plain = {name: _plain(value) for name, value in values.items()}
    with tempfile.NamedTemporaryFile(
        'w', prefix=f'{node.strip("/").replace("/", "_")}_overrides_', suffix='.yaml', delete=False
    ) as f:
        yaml.safe_dump({node: {'ros__parameters': plain}}, f)
    return [f.name, plain]


def _plain(value):
    """Return value with tuples turned into lists (YAML and rcl have no tuples)."""
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if isinstance(value, dict):
        return {k: _plain(v) for k, v in value.items()}
    return value
