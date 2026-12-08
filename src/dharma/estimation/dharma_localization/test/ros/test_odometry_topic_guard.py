"""Mode topic refuses bad odometry: an invalid pose never reaches /tf, a silent topic is stale."""

from __future__ import annotations

import math

import pytest

rclpy = pytest.importorskip('rclpy')

from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from test_odometry_mode import OdometryTopic, follows, overrides  # noqa: E402

from dharma_interfaces.msg import LocalizationStatus  # noqa: E402
from dharma_localization.localization_node import LocalizationNode  # noqa: E402
from dharma_utils.math import Pose2D  # noqa: E402
from dharma_utils.ros import LATCHED, compat  # noqa: E402
from dharma_utils.ros.convert import matrix_to_pose  # noqa: E402
from dharma_utils.testing import Collector, Spinner, wait_for  # noqa: E402

TOPIC = '/robot/odom'


class SilentDriver(OdometryTopic):
    """The topic driver, which can stop publishing."""

    def __init__(self):
        super().__init__(TOPIC)
        self.silent = False

    def publish(self):
        if not self.silent:
            super().publish()


@pytest.fixture
def topic_mode(tmp_path):
    """The node in mode topic, a driver on /robot/odom and a localization/status probe."""
    compat.init()
    node = LocalizationNode(
        parameter_overrides=overrides(tmp_path, 'topic', robot__odometry__rate_hz=20.0)
    )
    robot, probe = SilentDriver(), Node('mode_topic_guard_probe')
    status = Collector(probe, LocalizationStatus, '/localization/status', LATCHED)
    executor = MultiThreadedExecutor(num_threads=4)
    for each in (node, robot, probe):
        executor.add_node(each)
    spinner = Spinner(executor)
    yield node, robot, status
    spinner.stop()
    for each in (node, robot, probe):
        each.destroy_node()
    compat.try_shutdown()


def message(spoil=None) -> Odometry:
    """Return a valid odometry message at x = 3, spoiled when spoil is given."""
    msg = Odometry()
    msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
    msg.pose.pose = matrix_to_pose(Pose2D(3.0, 0.0, 0.0).to_matrix())
    if spoil is not None:
        spoil(msg)
    return msg


def zero_quaternion(msg):
    """Move the pose to x = 5 and leave the orientation unset (all zeros)."""
    msg.pose.pose.position.x = 5.0
    o = msg.pose.pose.orientation
    o.x = o.y = o.z = o.w = 0.0


def nan_position(msg):
    """Make the position NaN."""
    msg.pose.pose.position.x = math.nan


@pytest.mark.parametrize('spoil', [zero_quaternion, nan_position])
def test_an_invalid_pose_never_reaches_tf(topic_mode, spoil, monkeypatch):
    """A zero quaternion or a NaN position is dropped, not broadcast as odom -> base_link."""
    node, robot, _ = topic_mode
    robot.silent = True
    sent, send = [], node.tf_out.send
    monkeypatch.setattr(node.tf_out, 'send', lambda *args: sent.append(args) or send(*args))
    node.odometry.on_odometry(message(spoil))
    node.odometry.on_odometry(message())  # a valid message still goes out
    xs = [args[0][0, 3] for args in sent if args[1:3] == ('odom', 'base_link')]
    assert not any(math.isnan(x) or x == 5.0 for x in xs)
    assert xs.count(3.0) == 1


def test_a_silent_topic_goes_stale_and_comes_back(topic_mode):
    """A silent topic is stale: no tracking and an uncertain status naming it, until it resumes."""
    node, robot, status = topic_mode
    assert wait_for(lambda: follows(node, robot.pose), 5.0)
    robot.silent = True
    assert wait_for(lambda: node.odom_base() is None, 2.0)
    assert wait_for(lambda: stale(status.last), 3.0)
    with robot.lock:
        robot.pose = Pose2D(2.0, 0.5, -0.4)
    robot.silent = False
    assert wait_for(lambda: follows(node, Pose2D(2.0, 0.5, -0.4)), 3.0)
    assert wait_for(lambda: status.last.state == LocalizationStatus.LOCALIZED, 3.0)


def stale(msg) -> bool:
    """Return True when a status reports the stale odometry topic."""
    return (
        msg is not None
        and msg.state == LocalizationStatus.UNCERTAIN
        and 'stale' in msg.message
        and TOPIC in msg.message
    )
