"""How odometry reaches the node: robot.odometry.mode (bridge is covered by the node tests)."""

from __future__ import annotations

import json
import threading
import time

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')

from harness import BASE_CAM, TAG_IN_MAP  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402
import tf2_ros  # noqa: E402

from dharma_localization.localization_node import LocalizationNode  # noqa: E402
from dharma_utils.config import ConfigError  # noqa: E402
from dharma_utils.math import Pose2D, inverse, quat_from_matrix  # noqa: E402
from dharma_utils.ros import LATCHED, compat  # noqa: E402
from dharma_utils.ros.convert import (  # noqa: E402
    matrix_to_pose,
    transform_stamped,
    transform_to_matrix,
)
from dharma_utils.testing import Collector, Spinner, wait_for  # noqa: E402


class WheelOdometry(Node):
    """A robot driver that broadcasts odom -> base_link on TF itself."""

    def __init__(self):
        super().__init__('mode_tf_robot')
        self.broadcaster = tf2_ros.TransformBroadcaster(self)
        self.lock = threading.Lock()
        self.pose = Pose2D(1.0, -0.5, 0.3)
        self.create_timer(0.02, self.publish)

    def publish(self):
        with self.lock:
            matrix = self.pose.to_matrix()
        stamp = self.get_clock().now().to_msg()
        self.broadcaster.sendTransform(transform_stamped(matrix, 'odom', 'base_link', stamp))


class OdometryTopic(Node):
    """A robot driver that publishes its odometry as nav_msgs/Odometry only."""

    def __init__(self, topic: str):
        super().__init__('mode_topic_robot')
        self.pub = self.create_publisher(Odometry, topic, 10)
        self.lock = threading.Lock()
        self.pose = Pose2D(1.0, -0.5, 0.3)
        self.create_timer(0.02, self.publish)

    def publish(self, stamp=None):
        with self.lock:
            matrix = self.pose.to_matrix()
        msg = Odometry()
        msg.header.stamp = stamp or self.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
        msg.pose.pose = matrix_to_pose(matrix)
        self.pub.publish(msg)


class TaggedOdometryTopic(OdometryTopic):
    """The topic driver with a camera that sees the tag base_map (stamped like the odometry)."""

    def __init__(self, topic: str):
        super().__init__(topic)
        self.pose = Pose2D()
        self.dynamic = tf2_ros.TransformBroadcaster(self)
        self.static = tf2_ros.StaticTransformBroadcaster(self)
        stamp = self.get_clock().now().to_msg()
        self.static.sendTransform(transform_stamped(BASE_CAM, 'base_link', 'camera', stamp))

    def publish(self, stamp=None):
        stamp = self.get_clock().now().to_msg()
        super().publish(stamp)
        with self.lock:
            cam_tag = inverse(self.pose.to_matrix() @ BASE_CAM) @ TAG_IN_MAP
        self.dynamic.sendTransform(transform_stamped(cam_tag, 'camera', 'base_map', stamp))


def overrides(tmp_path, mode: str, **more) -> list[Parameter]:
    """Return the parameters of a node started in an odometry mode."""
    values = {'sites_dir': str(tmp_path), 'robot.odometry.mode': mode, 'assume_start_origin': True}
    values.update({name.replace('__', '.'): value for name, value in more.items()})
    return [Parameter(name, value=value) for name, value in values.items()]


@pytest.fixture
def tf_mode(tmp_path):
    """The node in mode tf, a driver that broadcasts odom -> base_link and a probe."""
    compat.init()
    node = LocalizationNode(parameter_overrides=overrides(tmp_path, 'tf'))
    robot, probe = WheelOdometry(), Node('mode_tf_probe')
    static = Collector(probe, TFMessage, '/tf_static', LATCHED)
    executor = MultiThreadedExecutor(num_threads=4)
    for each in (node, robot, probe):
        executor.add_node(each)
    spinner = Spinner(executor)
    yield node, robot, probe, static
    spinner.stop()
    for each in (node, robot, probe):
        each.destroy_node()
    compat.try_shutdown()


def topics(node) -> set:
    return {getattr(s, 'topic_name', None) or s.topic for s in node.subscriptions}


def edge_rates(collector, window: float) -> dict:
    """Return the transforms per second of each /tf edge heard over the next window seconds."""
    start = len(collector.messages)
    time.sleep(window)
    counts = {}
    for msg in list(collector.messages)[start:]:
        for t in msg.transforms:
            edge = (t.header.frame_id, t.child_frame_id)
            counts[edge] = counts.get(edge, 0) + 1
    return {edge: count / window for edge, count in counts.items()}


def last_on(collector, parent: str, child: str):
    """Return the newest parent -> child matrix heard on /tf, or None."""
    for msg in reversed(list(collector.messages)):
        for t in msg.transforms:
            if (t.header.frame_id, t.child_frame_id) == (parent, child):
                return transform_to_matrix(t.transform)
    return None


def follows(node, target: Pose2D) -> bool:
    """Return True when the node's odom -> base and map -> base are the target pose."""
    odom_base, map_base = node.odom_base(), node.localizer.estimator.base_pose()
    if odom_base is None or map_base is None:
        return False
    return odom_base.distance(target) < 1e-6 and map_base.distance(target) < 1e-6


def test_tf_mode_follows_odom_base_on_tf_and_publishes_no_bridge(tf_mode):
    """A4: the driver's odom -> base_link is the odometry; no static bridge, no IMU."""
    node, robot, probe, static = tf_mode
    assert wait_for(lambda: follows(node, robot.pose), 5.0)
    assert node.localizer.estimator.source == 'origin'  # assume_start_origin works in mode tf
    with robot.lock:
        robot.pose = Pose2D(2.0, 0.5, -0.4)
    assert wait_for(lambda: follows(node, Pose2D(2.0, 0.5, -0.4)), 3.0)
    assert abs(node.odom_base().yaw + 0.4) < 1e-6
    assert probe.count_subscribers('/livox/imu') == 0
    assert [t.child_frame_id for msg in static.messages for t in msg.transforms] == []
    assert {'/tf', '/tf_static'} <= topics(node)  # the driver's odom->base comes on TF


def run_topic_mode(tmp_path, topic: str, **more):
    """Start the node in mode topic next to a driver on topic; return the TFs it heard."""
    compat.init()
    try:
        node = LocalizationNode(parameter_overrides=overrides(tmp_path, 'topic', **more))
    except Exception:
        compat.try_shutdown()
        raise
    robot, probe = OdometryTopic(topic), Node('mode_topic_probe')
    dynamic = Collector(probe, TFMessage, '/tf', 10)
    static = Collector(probe, TFMessage, '/tf_static', LATCHED)
    executor = MultiThreadedExecutor(num_threads=4)
    for each in (node, robot, probe):
        executor.add_node(each)
    spinner = Spinner(executor)
    try:
        assert wait_for(lambda: follows(node, robot.pose), 5.0)
        assert node.localizer.estimator.source == 'origin'
        with robot.lock:
            robot.pose = Pose2D(2.0, 0.5, -0.4)
        assert wait_for(lambda: follows(node, Pose2D(2.0, 0.5, -0.4)), 3.0)
        assert probe.count_subscribers('/livox/imu') == 0
        assert [t.child_frame_id for msg in static.messages for t in msg.transforms] == []
        # its own odom->base is looked up where it is broadcast: no TF listener, no tag poll
        assert not {'/tf', '/tf_static'} & topics(node)
        assert node.tag_input.timer.is_canceled()
        rates = edge_rates(dynamic, 1.0)  # map->odom at publish_hz, odom->base per message
        assert 10.0 <= rates.get(('map', 'odom'), 0.0) <= 30.0, rates
        assert 25.0 <= rates.get(('odom', 'base_link'), 0.0) <= 75.0, rates
        assert np.allclose(last_on(dynamic, 'map', 'odom'), np.eye(4), atol=1e-9)
        expected = Pose2D(2.0, 0.5, -0.4).to_matrix()
        assert np.allclose(last_on(dynamic, 'odom', 'base_link'), expected, atol=1e-9)
    finally:
        spinner.stop()
        for each in (node, robot, probe):
            each.destroy_node()
        compat.try_shutdown()


def test_topic_mode_turns_the_driver_odometry_into_odom_base_on_tf(tmp_path):
    """A4: robot.odometry.topic empty reads the driver's odom topic and broadcasts odom->base."""
    run_topic_mode(tmp_path, '/robot/odom')


def test_topic_mode_reads_the_named_odometry_topic(tmp_path):
    """robot.odometry.topic, when set, wins over the driver's odom topic."""
    run_topic_mode(tmp_path, '/wheels/odom', robot__odometry__topic='/wheels/odom')


def test_topic_mode_without_any_topic_names_the_parameter(tmp_path):
    """No odometry topic and no driver odom topic: the node refuses to start."""
    compat.init()
    try:
        with pytest.raises(ConfigError, match=r'robot\.odometry\.topic'):
            LocalizationNode(
                parameter_overrides=overrides(tmp_path, 'topic', robot__driver__odom_topic='')
            )
    finally:
        compat.try_shutdown()


def test_topic_mode_with_a_surveyed_tag_listens_to_tf_and_localizes_from_it(tmp_path):
    """A surveyed tag needs TF: the listener comes with the tag poll, detections localize."""
    pose = dict(zip('xyz', TAG_IN_MAP[:3, 3].tolist()))
    quat = dict(zip(('qx', 'qy', 'qz', 'qw'), quat_from_matrix(TAG_IN_MAP)))
    tags = tmp_path / 'tags.json'
    tags.write_text(json.dumps({'base_map': {'id': 0, 'family': 'tag36h11', 'size': 0.15,
                                             **pose, **quat}}))  # fmt: skip
    compat.init()
    params = overrides(tmp_path, 'topic', assume_start_origin=False, tags_file=str(tags))
    node = LocalizationNode(parameter_overrides=params)
    robot = TaggedOdometryTopic('/robot/odom')
    executor = MultiThreadedExecutor(num_threads=4)
    for each in (node, robot):
        executor.add_node(each)
    spinner = Spinner(executor)
    try:
        assert not node.tag_input.timer.is_canceled()
        assert wait_for(lambda: node.localizer.estimator.source == 'tag:base_map', 5.0)
        assert {'/tf', '/tf_static'} <= topics(node)
        assert wait_for(lambda: follows(node, Pose2D()), 3.0)
        with robot.lock:
            robot.pose = Pose2D(0.2, -0.1, 0.1)
        assert wait_for(lambda: follows(node, Pose2D(0.2, -0.1, 0.1)), 3.0)
        # a site without tags, loaded from another thread as load_tags is: the poll stops itself
        empty = tmp_path / 'no_tags.json'
        empty.write_text('{}')
        loaded, message = node.tag_files.load(str(empty))
        assert loaded and '0 tag(s) surveyed of 0' in message, message
        assert wait_for(node.tag_input.timer.is_canceled, 2.0)
        assert wait_for(lambda: follows(node, Pose2D(0.2, -0.1, 0.1)), 1.0)  # still running
    finally:
        spinner.stop()
        for each in (node, robot):
            each.destroy_node()
        compat.try_shutdown()
