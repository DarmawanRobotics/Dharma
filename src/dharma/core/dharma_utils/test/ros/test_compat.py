from __future__ import annotations

from dataclasses import dataclass
import signal
import threading
import time

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TransformStamped
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_msgs.msg import String
import tf2_ros

from dharma_utils.config import param
from dharma_utils.ros import LATCHED, DharmaNode, compat, run
from dharma_utils.ros.time import steady_clock
from dharma_utils.testing import Collector, Spinner, wait_for


@pytest.fixture
def ros():
    compat.init()
    yield
    compat.try_shutdown()


def test_init_and_shutdown_repeat():
    for _ in range(3):
        compat.init()
        assert rclpy.ok()
        compat.try_shutdown()
        assert not rclpy.ok()
        compat.try_shutdown()  # already stopped: no error


def test_init_after_rclpy_try_shutdown():
    compat.init()
    rclpy.try_shutdown()  # Foxy keeps the dead default context  # foxy: ok
    compat.init()
    node = rclpy.create_node('after_try_shutdown')
    node.destroy_node()
    compat.try_shutdown()


def test_double_init_still_raises(ros):
    with pytest.raises(RuntimeError):
        compat.init()


def test_parameter_descriptor_drops_unknown_fields():
    descriptor = compat.parameter_descriptor(name='a', read_only=True, dynamic_typing=True)
    assert descriptor.name == 'a' and descriptor.read_only
    assert hasattr(descriptor, 'dynamic_typing') == compat.TYPED_PARAMETERS


def test_declare_empty_array_then_set(ros):
    node = rclpy.create_node('empty_array')
    descriptor = compat.parameter_descriptor(name='names')
    value = compat.declare_parameter(node, 'names', (), descriptor, Parameter.Type.STRING_ARRAY)
    assert value is None and compat.parameter_value(node, 'names') is None
    assert node.set_parameters([Parameter('names', value=['a', 'b'])])[0].successful
    assert list(compat.parameter_value(node, 'names')) == ['a', 'b']
    node.destroy_node()


@dataclass(frozen=True)
class Gains:
    gain: float = param(1.0, min=0.0, max=10.0)
    weights: tuple[float, ...] = param((1.0, 2.0))
    names: tuple[str, ...] = param(())


def test_float_parameters_accept_integers(ros):
    overrides = [Parameter('gain', value=2), Parameter('weights', value=[1, 2, 3])]
    node = DharmaNode('integers', parameter_overrides=overrides)
    cfg = node.declare_config(Gains)
    assert cfg.gain == 2.0 and isinstance(cfg.gain, float)
    assert cfg.weights == (1.0, 2.0, 3.0) and cfg.names == ()
    assert node.set_parameters([Parameter('gain', value=4)])[0].successful
    assert cfg.gain == 4.0
    assert not node.set_parameters([Parameter('gain', value=11)])[0].successful
    node.destroy_node()


@dataclass(frozen=True)
class Boxes:
    boxes: tuple[float, ...] = param(())


def test_an_empty_float_array_is_declared_and_read(ros):
    node = DharmaNode('empty_floats', parameter_overrides=[Parameter('boxes', value=[0.5, 1.5])])
    assert node.declare_config(Boxes).value.boxes == (0.5, 1.5)
    node.destroy_node()
    node = DharmaNode('no_floats')
    assert node.declare_config(Boxes).value.boxes == ()
    node.destroy_node()


def test_timers_on_steady_and_ros_clocks(ros):
    node = DharmaNode('steady_timers')
    ticks = {'steady': 0, 'ros': 0, 'raw': 0}

    def counter(name):
        return lambda: ticks.update({name: ticks[name] + 1})

    node.every(0.01, counter('steady'), steady=True)
    node.every(0.01, counter('ros'))
    compat.create_timer(node, 0.01, counter('raw'), clock=steady_clock())
    executor = compat.make_executor(1)
    executor.add_node(node)
    spinner = Spinner(executor)
    assert wait_for(lambda: min(ticks.values()) >= 3, 3.0), ticks
    spinner.stop()
    node.destroy_node()


def test_make_executor_kinds(ros):
    assert isinstance(compat.make_executor(1), SingleThreadedExecutor)
    assert isinstance(compat.make_executor(3), MultiThreadedExecutor)
    # rclpy's with the take of Jazzy on Foxy and Humble too (test_rclpy_internals)
    assert isinstance(compat.make_executor(3), compat.MultiThreadedExecutor)


def test_run_returns_on_external_shutdown():
    hooks = []
    previous = signal.getsignal(signal.SIGTERM)

    def make():
        node = DharmaNode('external_shutdown')
        node.add_shutdown_hook(lambda: hooks.append('ran'))
        threading.Timer(0.3, compat.try_shutdown).start()
        return node

    start = time.monotonic()
    try:
        run(make)
    finally:
        signal.signal(signal.SIGTERM, previous)
    assert time.monotonic() - start < 3.0
    assert not rclpy.ok()
    assert hooks == []  # ROS is gone: hooks that publish cannot run


def test_tf_buffer_keeps_cache_sec():
    buffer = compat.tf_buffer(cache_sec=3.0)
    for sec in range(1, 11):
        t = TransformStamped()
        t.header.stamp = TimeMsg(sec=sec)
        t.header.frame_id, t.child_frame_id = 'a', 'b'
        t.transform.rotation.w = 1.0
        buffer.set_transform(t, 'test')
    assert buffer.lookup_transform('a', 'b', Time(seconds=9)).header.stamp.sec == 9
    with pytest.raises(tf2_ros.TransformException):
        buffer.lookup_transform('a', 'b', Time(seconds=2))


def test_latched_reaches_late_subscriber(ros):
    node = DharmaNode('latched_pub')
    node.latched(String, 'compat/latched').publish(String(data='kept'))
    executor = compat.make_executor(1)
    executor.add_node(node)
    spinner = Spinner(executor)
    collector = Collector(node, String, 'compat/latched', LATCHED)
    assert collector.wait(1, 3.0) and collector.last.data == 'kept'
    spinner.stop()
    node.destroy_node()


def test_resolve_topic_name_in_a_namespace(ros):
    node = rclpy.create_node('resolve_probe', namespace='/compat_ns')
    assert compat.resolve_topic_name(node, 'cloud') == '/compat_ns/cloud'
    assert compat.resolve_topic_name(node, '/abs/cloud') == '/abs/cloud'
    assert compat.resolve_topic_name(node, '~/out') == '/compat_ns/resolve_probe/out'
    assert compat.resolve_topic_name(node, 'cloud', only_expand=True) == '/compat_ns/cloud'
    node.destroy_node()


def test_subscription_without_event_handlers(ros):
    node = rclpy.create_node('compat_quiet_sub')
    try:
        quiet = node.create_subscription(
            String, 'quiet', lambda _: None, 10, event_callbacks=compat.no_event_handlers()
        )
        assert list(quiet.event_handlers) == []
    finally:
        node.destroy_node()


def test_collector_subscription_has_no_event_handlers(ros):
    node = rclpy.create_node('compat_quiet_collector')
    try:
        collector = Collector(node, String, 'quiet')
        assert list(collector.subscription.event_handlers) == []
    finally:
        node.destroy_node()


def test_dharma_node_subscriptions_have_no_event_handlers_by_default(ros):
    """Jazzy: an event handler busy-wakes a MultiThreadedExecutor; explicit callbacks stay."""
    node = DharmaNode('quiet_by_default')
    try:
        quiet = node.create_subscription(String, 'quiet', lambda _: None, 10)
        assert list(quiet.event_handlers) == []
        wanted = compat.SubscriptionEventCallbacks(liveliness=lambda _: None)
        watched = node.create_subscription(
            String, 'watched', lambda _: None, 10, event_callbacks=wanted
        )
        assert list(watched.event_handlers)
    finally:
        node.destroy_node()


def test_publisher_without_event_handlers(ros):
    node = rclpy.create_node('compat_quiet_pub')
    try:
        quiet = node.create_publisher(
            String, 'quiet', 10, event_callbacks=compat.no_publisher_event_handlers()
        )
        assert list(quiet.event_handlers) == []
    finally:
        node.destroy_node()


def handlers(publishers) -> int:
    return sum(len(list(p.event_handlers)) for p in publishers)


def test_dharma_node_publishers_have_no_event_handlers_by_default(ros):
    """rclpy's two default handlers per publisher are waitables every executor wake-up walks."""
    plain = rclpy.create_node('plain_publishers')
    node = DharmaNode('quiet_publishers')
    try:
        before = (len(list(plain.waitables)), len(list(node.waitables)))
        for n in (plain, node):
            n.create_publisher(String, 'quiet/a', 10)
            n.create_publisher(String, 'quiet/b', LATCHED)
        defaults = len(list(list(plain.publishers)[-1].event_handlers))  # Jazzy 2, Foxy 0
        assert len(list(plain.waitables)) == before[0] + 2 * defaults
        assert len(list(node.waitables)) == before[1]  # two publishers more, no waitable more
        broadcaster = tf2_ros.TransformBroadcaster(node)
        static = tf2_ros.StaticTransformBroadcaster(node)
        topics = {(getattr(p, 'topic_name', None) or p.topic).lstrip('/') for p in node.publishers}
        assert {'parameter_events', 'tf', 'tf_static', 'quiet/a'} <= topics
        assert handlers(node.publishers) == 0  # rclpy's own and tf2_ros' publishers too
        assert handlers(plain.publishers) == defaults * len(list(plain.publishers))
        assert broadcaster.pub_tf.event_handlers == [] and static.pub_tf.event_handlers == []
        wanted = compat.PublisherEventCallbacks(liveliness=lambda _: None)
        watched = node.create_publisher(String, 'watched', 10, event_callbacks=wanted)
        assert list(watched.event_handlers)  # asked for: kept
    finally:
        plain.destroy_node()
        node.destroy_node()
