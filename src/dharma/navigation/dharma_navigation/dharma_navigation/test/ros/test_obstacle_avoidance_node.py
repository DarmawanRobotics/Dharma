"""obstacle_avoidance_node in-process: blind scans are an emergency, policies switch live."""

import math

from conftest import spin
import rclpy
from rclpy.parameter import Parameter

from dharma_interfaces.msg import AvoidanceCommand, SectorScan
from dharma_navigation.obstacle_avoidance_node import ObstacleAvoidanceNode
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
