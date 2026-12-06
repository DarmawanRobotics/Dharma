"""Mode topic refuses bad odometry: an invalid pose never reaches /tf, a silent topic is stale."""

from __future__ import annotations

import math
import time

import pytest

rclpy = pytest.importorskip('rclpy')

from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from test_odometry_mode import OdometryTopic, follows, overrides  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

from dharma_localization.localization_node import LocalizationNode  # noqa: E402
from dharma_utils.math import Pose2D  # noqa: E402
from dharma_utils.ros import compat  # noqa: E402
from dharma_utils.ros.convert import matrix_to_pose  # noqa: E402
from dharma_utils.testing import Collector, Spinner, wait_for  # noqa: E402

TOPIC = '/robot/odom'


class SpoilingDriver(OdometryTopic):
    """The topic driver, whose messages can be spoiled or stopped."""

    def __init__(self):
        super().__init__(TOPIC)
        self.spoil = None  # callable that edits the message before it is published
        self.silent = False

    def publish(self):
        if self.silent:
            return
        with self.lock:
            matrix, spoil = self.pose.to_matrix(), self.spoil
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
        msg.pose.pose = matrix_to_pose(matrix)
        if spoil is not None:
            spoil(msg)
        self.pub.publish(msg)


@pytest.fixture
def topic_mode(tmp_path):
    """The node in mode topic, a driver on /robot/odom and a /tf probe."""
    compat.init()
    node = LocalizationNode(
        parameter_overrides=overrides(tmp_path, 'topic', robot__odometry__rate_hz=20.0)
    )
    robot, probe = SpoilingDriver(), Node('mode_topic_guard_probe')
    dynamic = Collector(probe, TFMessage, '/tf', 50)
    executor = MultiThreadedExecutor(num_threads=4)
    for each in (node, robot, probe):
        executor.add_node(each)
    spinner = Spinner(executor)
    yield node, robot, dynamic
    spinner.stop()
    for each in (node, robot, probe):
        each.destroy_node()
    compat.try_shutdown()


def odom_base_on_tf(dynamic) -> list:
    """Return every odom -> base_link transform heard on /tf."""
    return [t.transform for m in dynamic.messages for t in m.transforms
            if (t.header.frame_id, t.child_frame_id) == ('odom', 'base_link')]  # fmt: skip


def zero_quaternion(msg):
    """Move the pose to x = 5 and leave the orientation unset (all zeros)."""
    msg.pose.pose.position.x = 5.0
    o = msg.pose.pose.orientation
    o.x = o.y = o.z = o.w = 0.0


def nan_position(msg):
    """Make the position NaN."""
    msg.pose.pose.position.x = math.nan


@pytest.mark.parametrize('spoil', [zero_quaternion, nan_position])
def test_an_invalid_pose_never_reaches_tf(topic_mode, spoil):
    """A zero quaternion or a NaN position is dropped, not broadcast as odom -> base_link."""
    node, robot, dynamic = topic_mode
    assert wait_for(lambda: follows(node, robot.pose), 5.0)
    with robot.lock:
        robot.spoil = spoil
    time.sleep(0.5)  # the driver publishes 25 spoiled messages meanwhile
    for t in odom_base_on_tf(dynamic):
        assert all(math.isfinite(v) for v in (t.translation.x, t.translation.y))
        assert abs(t.translation.x - 5.0) > 1e-6
    assert node.odom_base() is None or node.odom_base().distance(robot.pose) < 1e-6


def test_a_silent_topic_goes_stale_and_comes_back(topic_mode):
    """When the topic stops, odom -> base is stale: the node stops tracking until it resumes."""
    node, robot, _ = topic_mode
    assert wait_for(lambda: follows(node, robot.pose), 5.0)
    robot.silent = True
    assert wait_for(lambda: node.odom_base() is None, 2.0)
    with robot.lock:
        robot.pose = Pose2D(2.0, 0.5, -0.4)
    robot.silent = False
    assert wait_for(lambda: follows(node, Pose2D(2.0, 0.5, -0.4)), 3.0)
