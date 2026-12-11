"""Differences between the supported ROS 2 distributions (Foxy, Humble, Jazzy) behind one API."""

from __future__ import annotations

import inspect
import os
import time

from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.duration import Duration
import rclpy.exceptions
import rclpy.executors
from rclpy.executors import SingleThreadedExecutor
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
    from rclpy.event_handler import PublisherEventCallbacks, SubscriptionEventCallbacks  # Iron+
except ImportError:  # Foxy, Humble
    from rclpy.qos_event import PublisherEventCallbacks, SubscriptionEventCallbacks

try:
    from rclpy.signals import SignalHandlerOptions  # foxy: ok
except ImportError:  # Foxy: rclpy only wakes executors on SIGINT and chains to Python
    SignalHandlerOptions = None

try:
    from rclpy.experimental import EventsExecutor  # Jazzy (rclpy 7.1.4+) and later
except ImportError:  # Foxy, Humble: no events executor
    EventsExecutor = None

try:
    from rclpy.exceptions import InvalidHandle  # foxy: ok
except ImportError:  # Foxy
    from rclpy.handle import InvalidHandle


class MultiThreadedExecutor(rclpy.executors.MultiThreadedExecutor):
    """rclpy's MultiThreadedExecutor; a subscription destroyed after the wait gives no message."""

    def _take_subscription(self, sub):
        # A node may destroy a subscription on one thread (release_tf(), an input it holds only
        # while needed) after the wait found it ready and before a worker takes its message.
        # Foxy and Humble then raise InvalidHandle here, outside the handler's try/finally: the
        # callback group stays busy and spin_once raises the error, which ends the node. Jazzy
        # catches it and runs no callback; this does the same on every distro.
        try:
            return super()._take_subscription(sub)
        except InvalidHandle:
            return None  # Foxy, Humble: no message, no callback; Jazzy: no work


EVENTS_ENV = 'DHARMA_EVENTS_EXECUTOR'
"""Environment override of run(events=...): 1 for every single-threaded node, 0 for none."""
EVENTS_ON = frozenset({'1', 'true', 'yes', 'on'})
EVENTS_OFF = frozenset({'0', 'false', 'no', 'off'})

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


def events_wanted(requested: bool = False) -> bool:
    """Return requested unless DHARMA_EVENTS_EXECUTOR says 1 (on) or 0 (off)."""
    value = os.environ.get(EVENTS_ENV, '').strip().lower()
    if value in EVENTS_ON:
        return True
    if value in EVENTS_OFF:
        return False
    return bool(requested)


def make_executor(threads: int = 1, context=None, events: bool = False):
    """Return a single-threaded executor (events: rclpy's EventsExecutor if it has one) or more."""
    if threads > 1:  # this module's MultiThreadedExecutor
        return MultiThreadedExecutor(num_threads=threads, context=context)
    if events and EventsExecutor is not None:
        # experimental in rclpy: callbacks from C++ without the wait set rebuilt for each one
        return EventsExecutor(context=context)
    return SingleThreadedExecutor(context=context)


def is_events_executor(executor) -> bool:
    """Return True for rclpy's EventsExecutor (a C++ class, not a subclass of Executor)."""
    return type(executor).__name__ == 'EventsExecutor'


def _thread_pool(executor):
    """Return the ThreadPoolExecutor of a MultiThreadedExecutor, None for a single-threaded one."""
    return getattr(executor, '_executor', None)  # rclpy has no public name for it


def _workers(pool) -> list:
    """Return the threads of a ThreadPoolExecutor (its shutdown waits for them without timeout)."""
    return list(getattr(pool, '_threads', ()))


def stop_executor(executor, timeout_sec: float = 2.0) -> bool:
    """Stop an executor; running callbacks get timeout_sec to finish; return True if all did."""
    deadline = time.monotonic() + max(timeout_sec, 0.0)
    pool = _thread_pool(executor)
    finished = True
    if pool is not None:
        pool.shutdown(wait=False)  # queued handlers still run (and take), new ones are refused
        for thread in _workers(pool):
            thread.join(max(deadline - time.monotonic(), 0.0))
            finished = finished and not thread.is_alive()
    kwargs = {}
    try:
        parameters = inspect.signature(executor.shutdown).parameters
    except (TypeError, ValueError):  # a C++ method (the EventsExecutor) has no signature
        parameters = {}
    if 'wait_for_threads' in parameters:  # Jazzy
        kwargs['wait_for_threads'] = False
    remaining = max(deadline - time.monotonic(), 0.0)
    return bool(executor.shutdown(timeout_sec=remaining, **kwargs)) and finished


def no_event_handlers() -> SubscriptionEventCallbacks:
    """Return event_callbacks for create_subscription that add no QoS event handler."""
    # Each event handler is a waitable; on Jazzy any of them makes a MultiThreadedExecutor wake
    # thousands of times a second once a publisher is matched. Without use_default_callbacks
    # (older rclpy) a callback that is not set adds no handler.
    if 'use_default_callbacks' in inspect.signature(SubscriptionEventCallbacks).parameters:
        return SubscriptionEventCallbacks(use_default_callbacks=False)
    return SubscriptionEventCallbacks()


def no_publisher_event_handlers() -> PublisherEventCallbacks:
    """Return event_callbacks for create_publisher that add no QoS event handler."""
    # Humble+ give every publisher an incompatible QoS handler (Jazzy also incompatible type):
    # waitables that every wake-up of the executor walks. Foxy adds none that are not set.
    if 'use_default_callbacks' in inspect.signature(PublisherEventCallbacks).parameters:
        return PublisherEventCallbacks(use_default_callbacks=False)
    return PublisherEventCallbacks()


def create_timer(node, period: float, callback, *, group=None, clock=None):
    """Create a timer on clock (None: the node clock, ROS time); same call on every distro."""
    return node.create_timer(period, callback, callback_group=group, clock=clock)


def parameter_descriptor(**fields) -> ParameterDescriptor:
    """Return a ParameterDescriptor, dropping fields this distro does not have."""
    return ParameterDescriptor(**{k: v for k, v in fields.items() if k in DESCRIPTOR_FIELDS})


def declare_parameter(node, name: str, default, descriptor: ParameterDescriptor, array_type=None):
    """Declare a parameter and return its value; an empty array default needs array_type."""
    if default is None or (array_type is not None and len(default) == 0):
        default = array_type if (TYPED_PARAMETERS and array_type is not None) else None
        if default is not None:  # rclpy refuses a given type with dynamic typing (empty floats)
            descriptor.dynamic_typing = False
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


def parameter_overrides(node) -> dict:
    """Return name -> value of the parameters node was given at start, declared or not."""
    # From the parameter files, the command line and the constructor. rclpy has no public
    # reader for them on any distro (rclcpp has get_parameter_overrides).
    given = getattr(node, '_parameter_overrides', None) or {}
    return {name: parameter.value for name, parameter in given.items()}


def wrap_publish(publisher, wrap):
    """Replace publisher.publish by wrap(publisher.publish) and return the publisher."""
    # Foxy's create_publisher takes no publisher_class, so the instance is changed on every distro.
    publisher.publish = wrap(publisher.publish)
    return publisher


class _CacheTime(Duration):
    """A Duration that compares unequal to None (Foxy's tf2_ros Buffer tests ``!= None``)."""

    def __eq__(self, other) -> bool:
        return other is not None and super().__eq__(other)

    def __ne__(self, other) -> bool:
        return not self.__eq__(other)

    __hash__ = Duration.__hash__


def resolve_topic_name(node, name: str, *, only_expand: bool = False) -> str:
    """Return topic name fully qualified as node sees it (Foxy: without remapping)."""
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
    'EVENTS_ENV',
    'TYPED_PARAMETERS',
    'EventsExecutor',
    'ExternalShutdownException',
    'InvalidHandle',
    'MultiThreadedExecutor',
    'ParameterUninitializedException',
    'SignalHandlerOptions',
    'create_timer',
    'declare_parameter',
    'events_wanted',
    'init',
    'is_events_executor',
    'make_executor',
    'no_event_handlers',
    'no_publisher_event_handlers',
    'parameter_descriptor',
    'parameter_overrides',
    'parameter_value',
    'resolve_topic_name',
    'stop_executor',
    'tf_buffer',
    'try_shutdown',
    'wrap_publish',
]
