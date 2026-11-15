"""Launch helpers that work on Foxy, Humble and Jazzy (launch files never branch on the distro)."""

from __future__ import annotations

import inspect
import tempfile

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


RESPAWN = _accepts(Node, 'respawn')
"""Processes can be respawned after a crash (Galactic+; on Foxy a crashed node stays down)."""
ROS_ARGUMENTS = _accepts(Node, 'ros_arguments')
FORWARDING = _accepts(GroupAction, 'forwarding')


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
