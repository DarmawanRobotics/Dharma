"""
Differences between the supported ROS 2 distributions (Foxy, Humble, Jazzy) behind one API.

Packages call these helpers instead of checking ``ROS_DISTRO``; every helper detects the
feature it needs, so a backport or a newer distribution simply takes the modern path.
"""

from __future__ import annotations

import inspect
import os
import time

from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.duration import Duration
import rclpy.exceptions
import rclpy.executors
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
import rclpy.utilities
from tf2_ros import Buffer

DISTRO = os.environ.get('ROS_DISTRO', '')
"""The distribution name from the environment, for logs and reports only (never branch on it)."""


class _ExternalShutdownError(Exception):
    """Stand-in for rclpy's ExternalShutdownException where rclpy does not define it."""


class _UninitializedError(Exception):
    """Stand-in for ParameterUninitializedException (Foxy: never raised)."""


ExternalShutdownException = getattr(
    rclpy.executors, 'ExternalShutdownException', _ExternalShutdownError
)
"""Raised by spin calls when the context is shut down from outside (catch it with Ctrl-C)."""

ParameterUninitializedException = getattr(
    rclpy.exceptions, 'ParameterUninitializedException', _UninitializedError
)
"""Raised when reading a statically typed parameter without a value (Humble+)."""

try:
    from rclpy.signals import SignalHandlerOptions  # foxy: ok
except ImportError:  # Foxy: rclpy only wakes executors on SIGINT and chains to Python
    SignalHandlerOptions = None

DESCRIPTOR_FIELDS = frozenset(ParameterDescriptor.get_fields_and_field_types())
TYPED_PARAMETERS = 'dynamic_typing' in DESCRIPTOR_FIELDS
"""True when parameters are statically typed (Galactic+): a float rejects an int unless
``dynamic_typing`` is set, and a parameter can be declared with a type but no value."""


def init(args=None, context=None):
    """rclpy.init with SIGINT / SIGTERM left to Python (KeyboardInterrupt) on every distro."""
    kwargs = {}
    if SignalHandlerOptions is not None:
        kwargs['signal_handler_options'] = SignalHandlerOptions.NO
    try:
        rclpy.init(args=args, context=context, **kwargs)
    except RuntimeError:
        # Foxy: rclpy.try_shutdown() leaves a dead default context that cannot be initialized
        # again; drop it (as rclpy.shutdown() does) and initialize a fresh one.
        if context is not None or rclpy.ok():
            raise
        rclpy.utilities.get_default_context(shutting_down=True)
        rclpy.init(args=args, **kwargs)


def try_shutdown(context=None):
    """Shut the context down if it is still running; it can be initialized again afterwards."""
    if not rclpy.ok(context=context):
        return
    try:
        # Not rclpy.try_shutdown: on Foxy it keeps the dead context as the default one.
        rclpy.shutdown(context=context)
    except RuntimeError:
        if rclpy.ok(context=context):
            raise


def make_executor(threads: int = 1, context=None):
    """Return a single-threaded executor, or a multi-threaded one for threads > 1."""
    if threads > 1:
        return MultiThreadedExecutor(num_threads=threads, context=context)
    return SingleThreadedExecutor(context=context)


def stop_executor(executor, timeout_sec: float = 2.0) -> bool:
    """
    Stop an executor: no callback starts any more and nothing is taken from the middleware.

    Callbacks already running (the worker threads of a multi-threaded executor) get up to
    timeout_sec to finish. Returns True when everything finished in time. Same behaviour on
    every distro: Jazzy's Executor.shutdown does not wait for running callbacks and its
    MultiThreadedExecutor joins its threads without a timeout.
    """
    deadline = time.monotonic() + max(timeout_sec, 0.0)
    pool = getattr(executor, '_executor', None)  # MultiThreadedExecutor's ThreadPoolExecutor
    finished = True
    if pool is not None:
        pool.shutdown(wait=False)  # queued handlers still run (and take), new ones are refused
        for thread in list(getattr(pool, '_threads', ())):
            thread.join(max(deadline - time.monotonic(), 0.0))
            finished = finished and not thread.is_alive()
    kwargs = {}
    if 'wait_for_threads' in inspect.signature(executor.shutdown).parameters:  # Jazzy
        kwargs['wait_for_threads'] = False
    remaining = max(deadline - time.monotonic(), 0.0)
    return bool(executor.shutdown(timeout_sec=remaining, **kwargs)) and finished


def create_timer(node, period: float, callback, *, group=None, clock=None):
    """Create a timer on clock (None: the node clock, ROS time); same call on every distro."""
    return node.create_timer(period, callback, callback_group=group, clock=clock)


def parameter_descriptor(**fields) -> ParameterDescriptor:
    """Return a ParameterDescriptor, dropping fields this distro does not have."""
    return ParameterDescriptor(**{k: v for k, v in fields.items() if k in DESCRIPTOR_FIELDS})


def declare_parameter(node, name: str, default, descriptor: ParameterDescriptor, array_type=None):
    """
    Declare a parameter and return its value (None when it has none).

    An empty array default needs its element type on statically typed distros: pass the
    ``Parameter.Type`` as array_type and default None or ().
    """
    if default is None or (array_type is not None and len(default) == 0):
        default = array_type if (TYPED_PARAMETERS and array_type is not None) else None
    elif isinstance(default, tuple):
        default = list(default)
    param = node.declare_parameter(name, default, descriptor)
    try:
        return param.value
    except ParameterUninitializedException:
        return None


def parameter_value(node, name: str):
    """Return the current value of a declared parameter (None when it has none)."""
    try:
        return node.get_parameter(name).value
    except ParameterUninitializedException:
        return None


class _CacheTime(Duration):
    """A Duration that compares unequal to None (Foxy's tf2_ros Buffer tests ``!= None``)."""

    def __eq__(self, other) -> bool:
        return other is not None and super().__eq__(other)

    def __ne__(self, other) -> bool:
        return not self.__eq__(other)

    __hash__ = Duration.__hash__


def resolve_topic_name(node, name: str, *, only_expand: bool = False) -> str:
    """
    Return the fully qualified name of topic name as node sees it (namespace, ~, remapping).

    Foxy has no Node.resolve_topic_name: names are expanded there, remapping rules are not
    applied (the rcl API is missing from Foxy's rclpy).
    """
    resolve = getattr(node, 'resolve_topic_name', None)  # Galactic+
    if resolve is not None:
        return resolve(name, only_expand=only_expand)
    from rclpy.expand_topic_name import expand_topic_name

    return expand_topic_name(name, node.get_name(), node.get_namespace())


def tf_buffer(cache_sec: float = 10.0, node=None) -> Buffer:
    """Return a tf2_ros Buffer keeping cache_sec of history."""
    try:
        return Buffer(cache_time=Duration(seconds=cache_sec), node=node)
    except TypeError:  # Foxy: Duration(...) != None raises
        return Buffer(cache_time=_CacheTime(seconds=cache_sec), node=node)


__all__ = [
    'DESCRIPTOR_FIELDS',
    'DISTRO',
    'TYPED_PARAMETERS',
    'ExternalShutdownException',
    'ParameterUninitializedException',
    'SignalHandlerOptions',
    'create_timer',
    'declare_parameter',
    'init',
    'make_executor',
    'parameter_descriptor',
    'parameter_value',
    'resolve_topic_name',
    'stop_executor',
    'tf_buffer',
    'try_shutdown',
]
