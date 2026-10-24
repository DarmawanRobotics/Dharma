"""In-process test of odometry_monitor_node: typed status, restart event, turn in place."""

from __future__ import annotations

import math
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import Empty

from dharma_interfaces.msg import OdometryStatus
from dharma_odometry.odometry_monitor_node import OdometryMonitorNode
from dharma_utils.ros import LATCHED, compat
from dharma_utils.testing import Collector


class Rig:
    """The monitor, a helper node publishing /Odometry and collecting the outputs."""

    def __init__(self, name: str):
        self.node = OdometryMonitorNode(
            parameter_overrides=[
                Parameter('imu_topic', value=''),
                Parameter('leg_odom_topic', value=f'/{name}/leg_odom'),
                Parameter('robot.limits.max_vx', value=1.0),
            ]
        )
        self.helper = rclpy.create_node(f'{name}_helper')
        self.status = Collector(self.helper, OdometryStatus, 'odometry/status', LATCHED)
        self.restarts = Collector(self.helper, Empty, 'odometry/restarted', 10)
        self.pub = self.helper.create_publisher(Odometry, '/Odometry', 10)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.executor.add_node(self.helper)
        self.t = 1000.0

    def spin(self, seconds: float):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.005)

    def wait_matched(self):
        end = time.monotonic() + 5.0
        while time.monotonic() < end and not (
            self.pub.get_subscription_count() and self.node.restart_pub.get_subscription_count()
        ):
            self.spin(0.05)

    def odom(self, x: float, yaw: float = 0.0, dt: float = 0.1):
        self.t += dt
        msg = Odometry()
        msg.header.stamp.sec = int(self.t)
        msg.header.stamp.nanosec = round((self.t % 1.0) * 1e9) % 1_000_000_000
        msg.pose.pose.position.x = x
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.pub.publish(msg)
        self.spin(0.1)

    def close(self):
        self.executor.shutdown()
        self.helper.destroy_node()
        self.node.destroy_node()


def test_status_is_typed_and_restart_needs_gap_and_origin():
    compat.init()
    rig = Rig('monitor_restart')
    try:
        rig.wait_matched()
        rig.spin(0.3)
        assert rig.status.last.state == OdometryStatus.INITIALIZING
        for k in range(10):
            rig.odom(x=0.05 * k)
        last = rig.status.last
        assert last.state == OdometryStatus.OK and last.message == ''
        assert 0.3 < last.speed < 0.7
        rig.spin(1.0)  # estimator down (respawn): stale
        assert rig.status.last.state == OdometryStatus.LOST
        rig.odom(x=0.0, dt=4.0)  # back at the origin after the gap
        assert rig.restarts.wait(1, timeout=2.0)
        assert rig.status.last.state == OdometryStatus.LOST
        assert rig.status.last.message.startswith('restarted')
    finally:
        rig.close()
        compat.try_shutdown()


def test_turn_in_place_at_the_start_is_no_restart():
    """#7 through the node: yaw 90 -> 0 deg at 2 cm from the start."""
    compat.init()
    rig = Rig('monitor_turn')
    try:
        rig.wait_matched()
        for k in range(19):
            rig.odom(x=0.02, yaw=math.radians(90.0 - 5.0 * k))
        rig.spin(0.3)
        assert not rig.restarts.messages
        assert rig.status.last.state == OdometryStatus.OK
    finally:
        rig.close()
        compat.try_shutdown()


def test_invalid_parameter_set_is_rejected():
    compat.init()
    node = OdometryMonitorNode(parameter_overrides=[Parameter('imu_topic', value='')])
    try:
        result = node.set_parameters([Parameter('restart.gap_sec', value=0.2)])[0]
        assert not result.successful  # must stay above stale_sec
        assert node.set_parameters([Parameter('hold_sec', value=1.0)])[0].successful
        assert node.monitor.config.hold_sec == 1.0
    finally:
        node.destroy_node()
        compat.try_shutdown()
