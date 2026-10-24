"""
Launch helpers that work on Foxy, Humble and Jazzy (launch files never branch on the distro).

Foxy's launch has no ``respawn`` / ``respawn_delay``, no ``Node(ros_arguments=)`` and no
``GroupAction(forwarding=)``; these helpers use them where they exist.
"""

from __future__ import annotations

import inspect

from launch.actions import GroupAction
from launch_ros.actions import Node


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
