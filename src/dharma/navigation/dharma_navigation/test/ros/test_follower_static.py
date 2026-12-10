"""path_follower_node with the static rule: perception/safety_moving splits the safety scan."""

from __future__ import annotations

import math

import pytest
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, ReliabilityPolicy
from ros_rig import measured_robot

from dharma_interfaces.msg import SectorScan
from dharma_navigation.path_follower_node import PathFollowerNode
from dharma_navigation.utils.safety_inputs import MOVING_TOPIC, PAIR_WAIT_SEC
from dharma_utils.ros.time import monotonic

N = 36


def node(static: bool) -> PathFollowerNode:
    params = [Parameter('safety.static_enabled', value=static)]
    return PathFollowerNode(parameter_overrides=measured_robot() + params)


def sector_scan(ranges, sec=5, frame='base_link') -> SectorScan:
    msg = SectorScan(angle_min=-math.pi, angle_increment=2 * math.pi / N, range_max=8.0)
    msg.header.frame_id, msg.header.stamp.sec = frame, sec
    msg.ranges = [float(r) for r in ranges]
    return msg


@pytest.mark.parametrize('static', [False, True])
def test_safety_moving_is_read_with_the_static_rule_only(ros, static):
    follower = node(static)
    try:
        found = [s for s in follower.subscriptions if s.topic_name == f'/{MOVING_TOPIC}']
        assert len(found) == int(static)
        if static:  # newest only, as the safety scan
            qos = found[0].qos_profile
            assert (qos.depth, qos.history) == (1, HistoryPolicy.KEEP_LAST)
            assert qos.reliability == ReliabilityPolicy.BEST_EFFORT
    finally:
        follower.destroy_node()


def test_the_safety_scan_is_split_by_its_moving_scan(ros):
    follower = node(True)
    try:
        scan = [8.0] * N
        scan[18] = 1.0  # ahead: static (the moving scan has nothing there)
        scan[20] = 1.5  # ahead left: moving (the same range)
        moving = [8.0] * N
        moving[20] = 1.5
        inputs = follower.inputs
        inputs.on_scan(sector_scan(scan))
        inputs.on_moving(sector_scan(moving))
        split, _, _ = inputs.read(monotonic())
        assert len(split.static_centres) == 1 and split.static_centres[0][0] > 0.9
        assert len(split.moving.seen_points) == 1
        inputs.on_scan(sector_scan(scan, sec=6))  # its moving scan never comes
        late, _, _ = inputs.read(monotonic() + PAIR_WAIT_SEC + 0.05)
        assert late.still is None and len(late.seen_points) == 2  # every obstacle moving
    finally:
        follower.destroy_node()
