"""How odometry reaches the node: robot.odometry.mode (bridge is covered by the node tests)."""

from __future__ import annotations

import threading

import pytest

rclpy = pytest.importorskip('rclpy')

from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402
import tf2_ros  # noqa: E402

from dharma_localization.localization_node import LocalizationNode  # noqa: E402
from dharma_utils.config import ConfigError  # noqa: E402
from dharma_utils.math import Pose2D  # noqa: E402
from dharma_utils.ros import LATCHED, compat  # noqa: E402
from dharma_utils.ros.convert import transform_stamped  # noqa: E402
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


def overrides(tmp_path, mode: str) -> list[Parameter]:
    """Return the parameters of a node started in an odometry mode."""
    values = {'sites_dir': str(tmp_path), 'robot.odometry.mode': mode, 'assume_start_origin': True}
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


def test_topic_mode_refuses_to_start_until_supported(tmp_path):
    """Mode topic is not built yet: the node names the parameter instead of bridging silently."""
    compat.init()
    try:
        with pytest.raises(ConfigError, match=r'robot\.odometry\.mode'):
            LocalizationNode(parameter_overrides=overrides(tmp_path, 'topic'))
    finally:
        compat.try_shutdown()
