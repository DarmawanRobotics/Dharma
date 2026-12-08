"""Launch helpers that work on Foxy, Humble and Jazzy (launch files never branch on the distro)."""

from __future__ import annotations

import inspect
import os
import tempfile

from launch.actions import GroupAction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
import yaml

from dharma_utils.ros.run import EXIT_CONFIG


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
ALL = '/**'  # the section every node reads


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
    # on Foxy each file becomes a copy for this node that ends where Galactic+ rcl would
    found = _node_files(parameter_files(defaults, files), node, namespace or '')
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
    """Return path, or on Foxy a copy with each '/**/<node>' section under the node's full name."""
    if WILDCARD_SECTIONS:
        return path
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    if not any(str(key).startswith(WILDCARD) for key in data):
        return path
    sections = {}
    names = {}
    for raw, section in data.items():
        key = str(raw)
        name = full_name(key[len(WILDCARD) :], namespace) if key.startswith(WILDCARD) else key
        if name in names:
            raise ValueError(f'{path}: {names[name]!r} and {key!r} both name {name}')
        names[name] = key
        sections[name] = section
    stem = os.path.splitext(os.path.basename(path))[0]
    with tempfile.NamedTemporaryFile('w', prefix=f'{stem}_', suffix='.yaml', delete=False) as f:
        yaml.safe_dump(sections, f, sort_keys=False)
    return f.name


def _node_files(paths: list, node: str, namespace: str = '') -> list:
    """Return paths, or on Foxy copies for node alone that resolve its sections as Galactic+."""
    if WILDCARD_SECTIONS:
        return paths
    datas = [_loaded(path) for path in paths]
    if not any(key.startswith(WILDCARD) for data in datas for key in data):
        return paths
    own, name = WILDCARD + node, full_name(node, namespace)
    # rcl from Galactic on keeps one section per name across the files, a later file's values
    # laid over it, and applies the sections in the order their names first appear
    seen = {}
    found = []
    for path, data in zip(paths, datas):
        if own in data and name in data:
            first, second = sorted((own, name), key=list(data).index)
            raise ValueError(f'{path}: {first!r} and {second!r} both name {name}')
        for key in (k for k in data if k in (ALL, own)):
            seen[key] = _merged(seen.get(key), data[key])
        if not any(key == ALL or key.startswith(WILDCARD) for key in data):
            found.append(path)
            continue
        # the copy goes to this node only, so '/**' in it means this node in any namespace; it
        # holds the node's values up to this file, so the last copy Foxy reads has the final ones
        resolved = None
        for section in seen.values():
            resolved = _merged(resolved, section)
        sections = {} if resolved is None else {ALL: resolved}
        sections.update((k, v) for k, v in data.items() if k != ALL and not k.startswith(WILDCARD))
        found.append(_written(path, sections))
    return found


def _loaded(path: str) -> dict:
    """Return the sections of a parameter file by their names as text."""
    with open(path) as f:
        return {str(key): section for key, section in (yaml.safe_load(f) or {}).items()}


def _written(path: str, sections: dict) -> str:
    """Write sections to a temporary copy named after path; return its path."""
    stem = os.path.splitext(os.path.basename(path))[0]
    with tempfile.NamedTemporaryFile('w', prefix=f'{stem}_', suffix='.yaml', delete=False) as f:
        yaml.dump(sections, f, Dumper=_NoAliases, sort_keys=False)
    return f.name


def _merged(base, over):
    """Return over laid on base, dict by dict (a value of over wins)."""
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


def _stripped(value):
    """Return a text value without surrounding blanks; other values as they are."""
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


def stop_on_config_error(action):
    """Return the launch handler that shuts the launch down when action exits with EXIT_CONFIG."""

    def on_exit(event, context):
        if event.returncode == EXIT_CONFIG:
            return [Shutdown(reason=f'{event.action.name}: configuration error, see above')]
        return None

    return RegisterEventHandler(OnProcessExit(target_action=action, on_exit=on_exit))
