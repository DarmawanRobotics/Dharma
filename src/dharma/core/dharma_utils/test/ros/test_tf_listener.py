from __future__ import annotations

import threading
import time

import numpy as np
import pytest
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
import tf2_ros

from dharma_utils.math import make_transform, quat_from_rpy
from dharma_utils.ros import DharmaNode, TfCache, compat
from dharma_utils.ros.convert import transform_stamped, transform_to_matrix
from dharma_utils.ros.tf import CACHE_SEC, TF_DEPTH, lookup_in
from dharma_utils.testing import Spinner, wait_for

# A healthy executor wakes for the 50 Hz broadcast timer and the /tf callbacks: about 200 times a
# second. Default QoS event handlers on a subscription made a Jazzy MultiThreadedExecutor wake
# 7,000 to 17,000 times a second, which holds the GIL and starves the other threads.
MAX_WAKEUPS_PER_SEC = 1500.0


class CountingExecutor(compat.MultiThreadedExecutor):
    """The MultiThreadedExecutor of run(), counting its wait loops (each asks for the nodes)."""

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


class StaticOnly(DharmaNode):
    """A node that needs the URDF only."""

    TF_DYNAMIC = False


def test_a_static_only_listener_never_subscribes_tf(ros):
    """TF_DYNAMIC False: /tf_static only (a Python listener costs about 1 ms per /tf message)."""
    node = StaticOnly('tf_static_only')
    broadcaster = DharmaNode('tf_static_only_broadcaster')
    mount = make_transform((0.2, 0.0, 0.5), quat_from_rpy(0.0, 0.0, 0.0))
    odom = make_transform((1.0, 2.0, 0.0), quat_from_rpy(0.0, 0.0, 0.3))
    broadcaster.tf_out.send_static([(mount, 'base_link', 'imu_link')])
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(broadcaster)
    spinner = Spinner(executor)
    try:
        assert node.tf.listener.tf_sub is None
        assert {s.topic_name for s in node.subscriptions} == {'/tf_static'}
        assert wait_for(lambda: node.tf.static('base_link', 'imu_link') is not None, 3.0)
        assert np.allclose(node.tf.static('base_link', 'imu_link'), mount)
        for _ in range(10):
            broadcaster.tf_out.send(odom, 'odom', 'base_link')
        assert not wait_for(lambda: node.tf.lookup('odom', 'base_link') is not None, 0.5)
        node.tf.listener.unregister()
        assert not list(node.subscriptions)
    finally:
        spinner.stop()
        node.destroy_node()
        broadcaster.destroy_node()


def test_a_listener_that_falls_behind_keeps_only_the_newest_tf(ros):
    """/tf keeps TF_DEPTH messages: a late listener skips older ones instead of working through."""
    node = DharmaNode('tf_late_listener')
    cache = TfCache(node)  # its subscriptions exist; nothing spins it yet
    broadcaster = DharmaNode('tf_late_broadcaster')
    dynamic = tf2_ros.TransformBroadcaster(broadcaster)
    assert wait_for(lambda: dynamic.pub_tf.get_subscription_count() >= 1, 5.0)
    odom = make_transform((1.0, 0.0, 0.0), quat_from_rpy(0.0, 0.0, 0.0))
    count = 3 * TF_DEPTH
    for k in range(count):  # 0.1 s apart, 100 s onwards: all within the buffer's 10 s
        stamp = Time(nanoseconds=int((100.0 + 0.1 * k) * 1e9)).to_msg()
        dynamic.sendTransform(transform_stamped(odom, 'odom', 'base_link', stamp))
    time.sleep(0.5)  # every message reached the listener's reader
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    end = time.monotonic() + 1.0
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.01)
    newest = 100.0 + 0.1 * (count - 1)
    oldest_kept = newest - 0.1 * (TF_DEPTH - 1)
    for sec in (newest, oldest_kept):
        assert cache.buffer.lookup_transform('odom', 'base_link', Time(seconds=sec))
    with pytest.raises(tf2_ros.TransformException):
        cache.buffer.lookup_transform('odom', 'base_link', Time(seconds=oldest_kept - 0.15))
    compat.stop_executor(executor, 1.0)
    node.destroy_node()
    broadcaster.destroy_node()


def topics(node) -> set:
    return {getattr(s, 'topic_name', None) or s.topic for s in node.subscriptions}


def test_release_tf_unsubscribes_and_the_next_lookup_subscribes_again(ros):
    """An idle node drops its /tf readers; tf builds a new listener that finds the frames again."""
    node = DharmaNode('tf_release_listener')
    broadcaster = DharmaNode('tf_release_broadcaster')
    odom = make_transform((1.0, 2.0, 0.0), quat_from_rpy(0.0, 0.0, 0.3))
    broadcaster.create_timer(0.02, lambda: broadcaster.tf_out.send(odom, 'odom', 'base_link'))
    executor = compat.make_executor(2)  # as run() spins a node with threads=2
    executor.add_node(node)
    executor.add_node(broadcaster)
    spinner = Spinner(executor)
    try:
        node.release_tf()  # nothing to release yet
        assert not topics(node)
        first = node.tf
        assert wait_for(lambda: node.tf.lookup('odom', 'base_link') is not None, 3.0)
        assert topics(node) == {'/tf', '/tf_static'}
        node.release_tf()
        assert not topics(node)
        assert first.lookup('odom', 'base_link') is not None  # a held cache still answers
        assert wait_for(lambda: node.tf.lookup('odom', 'base_link') is not None, 3.0)
        assert node.tf is not first and topics(node) == {'/tf', '/tf_static'}
        assert np.allclose(node.tf.lookup('odom', 'base_link').matrix, odom)
    finally:
        spinner.stop()
        node.destroy_node()
        broadcaster.destroy_node()


def test_a_release_during_lookups_on_another_thread_does_not_raise(ros):
    node = DharmaNode('tf_release_race')
    broadcaster = DharmaNode('tf_release_race_broadcaster')
    odom = make_transform((1.0, 0.0, 0.0), quat_from_rpy(0.0, 0.0, 0.0))
    broadcaster.create_timer(0.01, lambda: broadcaster.tf_out.send(odom, 'odom', 'base_link'))
    # run()'s: a /tf message the wait found just before a release is skipped (Foxy, Humble too)
    executor = compat.make_executor(3)
    executor.add_node(node)
    executor.add_node(broadcaster)
    spinner = Spinner(executor)
    errors, found, done = [], [], threading.Event()

    def look():
        while not done.is_set():
            try:
                found.append(node.tf.lookup('odom', 'base_link') is not None)
            except Exception as error:  # the test fails on any of them
                errors.append(error)

    reader = threading.Thread(target=look, daemon=True)
    reader.start()
    try:
        for _ in range(30):
            time.sleep(0.02)
            node.release_tf()
        done.set()
        reader.join(5.0)
        assert not errors, errors
        assert found  # the reader kept looking up throughout
        assert wait_for(lambda: node.tf.lookup('odom', 'base_link') is not None, 3.0)
    finally:
        done.set()
        spinner.stop()
        node.destroy_node()
        broadcaster.destroy_node()


def stamped(sec: float, x: float):
    t = make_transform((x, 0.0, 0.0), quat_from_rpy(0.0, 0.0, 0.1 * x))
    return transform_stamped(t, 'odom', 'base_link', Time(nanoseconds=int(sec * 1e9)).to_msg())


@pytest.mark.parametrize(
    'stamp',
    [None, 100.25, 100.0, 101.0, 89.0, 101.5],
    ids=['latest', 'interpolated', 'first', 'last', 'too_old', 'future'],
)
def test_lookup_in_is_the_lookup_of_tf_cache(ros, stamp):
    """A private buffer answers like DharmaNode.tf: same matrix, stamp and age, same failures."""
    node = DharmaNode('tf_lookup_in')
    try:
        private = compat.tf_buffer(CACHE_SEC)
        for k in range(11):  # 100.0 .. 101.0 s, 0.1 s apart
            t = stamped(100.0 + 0.1 * k, 0.1 * k)
            node.tf.buffer.set_transform(t, 'test')
            private.set_transform(t, 'odometry')
        when = None if stamp is None else Time(nanoseconds=int(stamp * 1e9))
        cached = node.tf.lookup('odom', 'base_link', when)
        now = node.get_clock().now().nanoseconds * 1e-9
        if stamp in (89.0, 101.5):
            assert cached is None
            with pytest.raises(tf2_ros.TransformException):
                lookup_in(private, 'odom', 'base_link', when, now)
            return
        found = lookup_in(private, 'odom', 'base_link', when, now)
        assert np.array_equal(found.matrix, cached.matrix)
        assert found.stamp == cached.stamp == (101.0 if stamp is None else stamp)
        assert found.age == pytest.approx(cached.age, abs=0.5)  # the same clock, read later
        assert found.age == pytest.approx(now - found.stamp)
        msg = None if when is None else when.to_msg()
        by_msg = lookup_in(private, 'odom', 'base_link', msg, now)
        assert np.array_equal(by_msg.matrix, found.matrix)  # a stamp message works the same
    finally:
        node.destroy_node()


def test_tf_publisher_returns_the_transform_it_sent(ros):
    node = DharmaNode('tf_sent_back')
    try:
        odom = make_transform((1.0, 2.0, 0.0), quat_from_rpy(0.0, 0.0, 0.3))
        stamp = Time(nanoseconds=5_000_000_000).to_msg()
        sent = node.tf_out.send(odom, 'odom', 'base_link', stamp)
        assert (sent.header.frame_id, sent.child_frame_id) == ('odom', 'base_link')
        assert sent.header.stamp == stamp
        assert np.allclose(transform_to_matrix(sent.transform), odom)
    finally:
        node.destroy_node()
