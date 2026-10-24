"""obstacle_avoidance_node in-process: blind scans are an emergency, policies switch live."""

from __future__ import annotations

from dataclasses import dataclass
import math

from conftest import spin
from geometry_msgs.msg import Twist, Vector3
import rclpy
from rclpy.parameter import Parameter

from dharma_interfaces.msg import AvoidanceCommand, SectorScan
from dharma_navigation.core.avoidance import POLICIES, AvoidanceOut, AvoidancePolicy
from dharma_navigation.obstacle_avoidance_node import ObstacleAvoidanceNode
from dharma_utils.config import param
from dharma_utils.testing import Collector, wait_for


def scan(value: float) -> SectorScan:
    msg = SectorScan(angle_min=-math.pi / 2, angle_increment=math.pi / 32, range_max=8.0)
    msg.header.frame_id = 'base_link'
    msg.ranges = [value] * 32
    return msg


def test_blind_scan_is_an_emergency(ros):
    """F1: all sectors BLOCKED (0) or NaN: emergency, speed 0."""
    node = ObstacleAvoidanceNode()
    helper = rclpy.create_node('avoidance_helper')
    out = Collector(helper, AvoidanceCommand, 'navigation/avoidance')
    pub = helper.create_publisher(SectorScan, 'perception/sector_scan', 10)
    spinner = spin(node, helper)
    try:
        for value, emergency in ((8.0, False), (0.0, True), (math.nan, True), (8.0, False)):
            sent = scan(value)

            def seen(m=sent, e=emergency):
                pub.publish(m)
                return out.last is not None and out.last.emergency is e

            assert wait_for(seen, 3.0), value
        assert node.set_parameters([Parameter('policy', value='follow_gap')])[0].successful
        assert not node.set_parameters([Parameter('policy', value='nope')])[0].successful
        assert type(node.policy).__name__ == 'FollowGapAvoidance'
    finally:
        spinner.stop()
        node.destroy_node()
        helper.destroy_node()


def behind(value: float) -> SectorScan:
    """A 360 deg front scan with an obstacle at value m straight behind the robot."""
    msg = SectorScan(angle_min=-math.pi, angle_increment=math.pi / 36, range_max=8.0)
    msg.header.frame_id = 'base_link'
    angles = [-math.pi + (i + 0.5) * math.pi / 36 for i in range(72)]
    msg.ranges = [value if abs(a) > 2.9 else 8.0 for a in angles]
    return msg


def test_reversing_looks_behind_on_a_360_scan(ros):
    """360 deg avoidance: an obstacle behind matters only while navigation reverses."""
    node = ObstacleAvoidanceNode()
    helper = rclpy.create_node('avoidance_helper_360')
    out = Collector(helper, AvoidanceCommand, 'navigation/avoidance')
    pub = helper.create_publisher(SectorScan, 'perception/sector_scan', 10)
    cmd = helper.create_publisher(Twist, 'control/nav_cmd_vel', 10)
    spinner = spin(node, helper)
    try:
        for vx, emergency in ((0.3, False), (-0.1, True), (0.3, False)):

            def seen(v=vx, e=emergency):
                cmd.publish(Twist(linear=Vector3(x=v)))
                pub.publish(behind(0.5))
                return out.last is not None and out.last.emergency is e

            assert wait_for(seen, 3.0), vx
    finally:
        spinner.stop()
        node.destroy_node()
        helper.destroy_node()


@dataclass(frozen=True)
class DemoConfig:
    gain: float = param(0.5, min=0.0, max=1.0)


class DemoAvoidance(AvoidancePolicy):
    Config = DemoConfig

    def compute(self, angles, ranges, scan):
        return AvoidanceOut(velocity_scale=self.config.gain)


def test_plugin_policy_gets_its_own_parameters(ros, monkeypatch):
    """A registered plugin policy is configured through <name>.* like the built-in ones."""
    POLICIES.names()  # discover the installed policies first
    monkeypatch.setitem(POLICIES._classes, 'demo_plugin', DemoAvoidance)  # removed after the test
    node = ObstacleAvoidanceNode(
        parameter_overrides=[
            Parameter('policy', value='demo_plugin'),
            Parameter('demo_plugin.gain', value=0.3),
        ]
    )
    try:
        assert node.policy.config.gain == 0.3
        assert node.set_parameters([Parameter('demo_plugin.gain', value=0.8)])[0].successful
        assert node.policy.config.gain == 0.8
        assert not node.set_parameters([Parameter('demo_plugin.gain', value=2.0)])[0].successful
    finally:
        node.destroy_node()
