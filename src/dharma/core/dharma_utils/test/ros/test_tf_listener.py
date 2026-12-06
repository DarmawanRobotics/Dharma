from __future__ import annotations

import time

import pytest
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.time import Time

from dharma_utils.math import make_transform, quat_from_rpy
from dharma_utils.ros import DharmaNode, compat
from dharma_utils.ros.convert import transform_stamped
from dharma_utils.testing import Spinner, wait_for

# A healthy executor wakes for the 50 Hz broadcast timer and the /tf callbacks: about 200 times a
# second. Default QoS event handlers on a subscription made a Jazzy MultiThreadedExecutor wake
# 7,000 to 17,000 times a second, which holds the GIL and starves the other threads.
MAX_WAKEUPS_PER_SEC = 1500.0


class CountingExecutor(MultiThreadedExecutor):
    """A MultiThreadedExecutor that counts its wait loops (each one asks for the nodes)."""

    loops = 0

    def get_nodes(self):
        CountingExecutor.loops += 1
        return super().get_nodes()


@pytest.fixture
def ros():
    compat.init()
    yield
    compat.try_shutdown()


def test_listener_subscriptions_have_no_event_handlers(ros):
    node = DharmaNode('tf_quiet_listener')
    try:
        listener = node.tf.listener
        for sub in (listener.tf_sub, listener.tf_static_sub):
            assert list(getattr(sub, 'event_handlers', None) or []) == [], sub.topic_name
            assert isinstance(sub.callback_group, MutuallyExclusiveCallbackGroup)
    finally:
        node.destroy_node()


def test_listener_does_not_busy_wake_a_multithreaded_executor(ros):
    listener = DharmaNode('tf_wakeup_listener')
    broadcaster = DharmaNode('tf_wakeup_broadcaster')
    odom = make_transform((1.0, 2.0, 0.0), quat_from_rpy(0.0, 0.0, 0.3))
    broadcaster.create_timer(0.02, lambda: broadcaster.tf_out.send(odom, 'odom', 'base_link'))
    executor = CountingExecutor(num_threads=4)
    executor.add_node(listener)
    executor.add_node(broadcaster)
    spinner = Spinner(executor)
    try:
        assert wait_for(lambda: listener.tf.lookup('odom', 'base_link') is not None, 3.0)
        start, loops = time.monotonic(), CountingExecutor.loops
        time.sleep(2.0)
        rate = (CountingExecutor.loops - loops) / (time.monotonic() - start)
        assert rate < MAX_WAKEUPS_PER_SEC, f'{rate:.0f} executor wakeups per second'
    finally:
        spinner.stop()
        listener.destroy_node()
        broadcaster.destroy_node()


@pytest.mark.parametrize(('offset', 'fresh'), [(-0.2, True), (0.2, True), (5.0, False)])
def test_fresh_refuses_a_transform_stamped_in_the_future(ros, offset, fresh):
    """A sensor clock ahead of the node, or sim time before /clock, is no fresh transform."""
    node = DharmaNode('tf_future')
    now = node.get_clock().now().nanoseconds * 1e-9
    stamp = Time(nanoseconds=int((now + offset) * 1e9)).to_msg()
    odom = make_transform((1.0, 0.0, 0.0), quat_from_rpy(0.0, 0.0, 0.0))
    node.tf.buffer.set_transform(transform_stamped(odom, 'odom', 'base_link', stamp), 'test')
    result = node.tf.fresh('odom', 'base_link', 1.0)
    assert (result is not None) is fresh
    if not fresh:
        assert 'future' in node.tf.error
    node.destroy_node()
