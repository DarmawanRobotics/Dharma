"""obstacle_avoidance_node in-process: blind scans are an emergency, policies switch live."""

from __future__ import annotations

from dataclasses import dataclass
import math

from geometry_msgs.msg import Twist, Vector3
import pytest
import rclpy
from rclpy.parameter import Parameter
from ros_rig import spin
from visualization_msgs.msg import MarkerArray

from dharma_interfaces.msg import AvoidanceCommand, SectorScan
from dharma_navigation import obstacle_avoidance_node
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
    spinner = spin(node, helper, events=True)  # as main() runs it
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
    spinner = spin(node, helper, events=True)  # as main() runs it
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


def test_safe_distance_inside_the_emergency_reach_is_refused(ros):
    """Default body: front 0.40 m + emergency_distance 0.35 m reach 0.75 m from base_link."""
    node = ObstacleAvoidanceNode()
    try:
        result = node.set_parameters([Parameter('shared.safe_distance', value=0.6)])[0]
        assert not result.successful and 'safe_distance' in result.reason
        assert node.config.shared.safe_distance == 1.5
        assert node.set_parameters([Parameter('shared.safe_distance', value=0.9)])[0].successful
        result = node.set_parameters([Parameter('shared.emergency_distance', value=0.6)])[0]
        assert not result.successful and 'safe_distance' in result.reason
    finally:
        node.destroy_node()


def test_the_emergency_marker_shows_the_reach_in_the_direction_of_travel(ros):
    node = ObstacleAvoidanceNode()
    helper = rclpy.create_node('avoidance_helper_markers')
    markers = Collector(helper, MarkerArray, 'navigation/avoidance_markers')
    pub = helper.create_publisher(SectorScan, 'perception/sector_scan', 10)
    cmd = helper.create_publisher(Twist, 'control/nav_cmd_vel', 10)
    spinner = spin(node, helper, events=True)  # as main() runs it
    try:
        for vx, sign in ((0.3, 1.0), (-0.1, -1.0)):

            def drawn(v=vx, s=sign):
                cmd.publish(Twist(linear=Vector3(x=v)))
                pub.publish(behind(8.0))
                if markers.last is None:
                    return False
                xs = [p.x for p in markers.last.markers[0].points]
                return s * max(xs, key=abs) > 0.0

            assert wait_for(drawn, 3.0), vx
            points = markers.last.markers[0].points
            assert max(math.hypot(p.x, p.y) for p in points) == pytest.approx(0.75)
    finally:
        spinner.stop()
        node.destroy_node()
        helper.destroy_node()


def test_markers_are_drawn_only_for_a_subscriber_while_enabled(ros, monkeypatch):
    drawn = []
    draw = obstacle_avoidance_node.avoidance_markers
    monkeypatch.setattr(
        obstacle_avoidance_node, 'avoidance_markers', lambda *a: drawn.append(1) or draw(*a)
    )
    node = ObstacleAvoidanceNode()
    helper = rclpy.create_node('avoidance_helper_quiet')
    out = Collector(helper, AvoidanceCommand, 'navigation/avoidance')
    pub = helper.create_publisher(SectorScan, 'perception/sector_scan', 10)
    spinner = spin(node, helper)
    try:

        def answered(count):
            pub.publish(scan(8.0))
            return len(out.messages) >= count

        assert wait_for(lambda: answered(5), 3.0)
        assert not drawn  # nobody subscribes to navigation/avoidance_markers
        markers = Collector(helper, MarkerArray, 'navigation/avoidance_markers')
        assert wait_for(lambda: answered(0) and markers.last is not None, 3.0) and drawn
        assert node.set_parameters([Parameter('markers', value=False)])[0].successful
        answers = len(out.messages)
        assert wait_for(lambda: answered(answers + 2), 3.0)  # a scan in flight is done
        count, answers = len(drawn), len(out.messages)
        assert wait_for(lambda: answered(answers + 5), 3.0)
        assert len(drawn) == count  # markers off: none, with a subscriber too
    finally:
        spinner.stop()
        node.destroy_node()
        helper.destroy_node()
