"""rclpy's EventsExecutor behind make_executor(events=True): opt-in, overridable, same contract."""

from __future__ import annotations

import signal
import threading
import time

import pytest
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import String

from dharma_utils.ros import DharmaNode, compat, run
from dharma_utils.testing import Collector, Spinner, wait_for

EVENTS = compat.EventsExecutor is not None  # Jazzy (rclpy 7.1.4+); Foxy and Humble fall back
needs_events = pytest.mark.skipif(not EVENTS, reason='rclpy has no EventsExecutor')


@pytest.fixture
def ros():
    compat.init()
    yield
    compat.try_shutdown()


@pytest.fixture
def no_override(monkeypatch):
    monkeypatch.delenv(compat.EVENTS_ENV, raising=False)


def test_events_only_when_asked_and_single_threaded(ros):
    events = compat.make_executor(1, events=True)
    assert compat.is_events_executor(events) is EVENTS
    if not EVENTS:  # the fallback: the executor of before
        assert isinstance(events, SingleThreadedExecutor)
    assert isinstance(compat.make_executor(1), SingleThreadedExecutor)
    assert isinstance(compat.make_executor(3, events=True), MultiThreadedExecutor)
    for executor in (events, compat.make_executor(1)):
        assert compat.stop_executor(executor, 1.0)


@pytest.mark.parametrize(
    ('value', 'requested', 'wanted'),
    [
        (None, False, False),
        (None, True, True),
        ('1', False, True),
        (' On ', False, True),
        ('true', False, True),
        ('0', True, False),
        ('off', True, False),
        ('no', True, False),
        ('', True, True),
        ('maybe', True, True),  # not a switch: the node's own choice
    ],
)
def test_the_environment_overrides_the_node(monkeypatch, value, requested, wanted):
    if value is None:
        monkeypatch.delenv(compat.EVENTS_ENV, raising=False)
    else:
        monkeypatch.setenv(compat.EVENTS_ENV, value)
    assert compat.events_wanted(requested) is wanted


@needs_events
def test_stop_executor_takes_the_events_executor(ros):
    """Its shutdown is a C++ method without a signature: inspect.signature raised ValueError."""
    node = DharmaNode('events_stop')
    ticks = []
    node.every(0.01, lambda: ticks.append(1))
    executor = compat.make_executor(1, events=True)
    executor.add_node(node)
    deadline = time.monotonic() + 5.0
    while not ticks and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
    assert ticks
    assert compat.stop_executor(executor, 1.0)
    node.destroy_node()


@needs_events
def test_a_dharma_node_works_on_the_events_executor(ros):
    """Timers on both clocks, a subscription made while spinning, ros2 param set (a service)."""
    node = DharmaNode('events_node')
    node.declare_parameter('gain', 1.0)
    ticks = {'steady': 0, 'ros': 0}
    node.every(0.01, lambda: ticks.update(steady=ticks['steady'] + 1), steady=True)
    node.every(0.01, lambda: ticks.update(ros=ticks['ros'] + 1))
    helper = DharmaNode('events_helper')
    pub = helper.create_publisher(String, 'events/late', 10)
    executor = compat.make_executor(1, events=True)
    executor.add_node(node)
    executor.add_node(helper)
    spinner = Spinner(executor)
    try:
        assert wait_for(lambda: min(ticks.values()) >= 3, 3.0), ticks
        late = Collector(node, String, 'events/late')  # created while spinning
        assert wait_for(lambda: pub.get_subscription_count() == 1, 5.0)
        pub.publish(String(data='late'))
        assert late.wait(1, 3.0)
        setter = helper.create_client(SetParameters, '/events_node/set_parameters')
        gain = Parameter('gain', value=2.5).to_parameter_msg()
        request = SetParameters.Request(parameters=[gain])
        assert spinner.call(setter, request).results[0].successful
        assert node.get_parameter('gain').value == 2.5
    finally:
        spinner.stop()
        node.destroy_node()
        helper.destroy_node()


def test_run_with_events_returns_on_external_shutdown(no_override):
    previous = signal.getsignal(signal.SIGTERM)

    def make():
        node = DharmaNode('events_external_shutdown')
        threading.Timer(0.3, compat.try_shutdown).start()
        return node

    start = time.monotonic()
    try:
        run(make, events=True)
    finally:
        signal.signal(signal.SIGTERM, previous)
    assert time.monotonic() - start < 3.0
    assert not rclpy.ok()
