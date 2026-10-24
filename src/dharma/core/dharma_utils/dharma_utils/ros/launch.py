"""
Launch helpers that work on Foxy, Humble and Jazzy (launch files never branch on the distro).

Foxy's launch has no ``respawn`` / ``respawn_delay``, no ``Node(ros_arguments=)`` and no
``GroupAction(forwarding=)``; these helpers use them where they exist. ``node_overrides``
makes launch arguments win over a package defaults file on Foxy as well.
"""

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
    """
    Return a GroupAction; forwarding=False is honoured where supported (Humble+).

    On Foxy the actions still see the caller's launch configurations, so included launch files
    must receive every argument explicitly.
    """
    if FORWARDING:
        return GroupAction(actions, scoped=scoped, forwarding=forwarding)  # foxy: ok
    return GroupAction(actions, scoped=scoped)


def node_overrides(node: str, values: dict) -> list:
    """
    Return the ``parameters`` entries that apply values over the package defaults of node.

    launch_ros writes a dict under ``/**``, and Foxy applies the entries under the node's name
    over ``/**`` ones whatever the file order, so a launch argument passed as a dict would lose
    against the node's section of the defaults file. The values are therefore also written to
    a file under node (the key the defaults file uses, usually the node name); the dict stays
    for a node pushed into a namespace. Values must be plain (resolved, e.g. in an
    OpaqueFunction); tuples become lists. No values: [].
    """
    if not values:
        return []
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
