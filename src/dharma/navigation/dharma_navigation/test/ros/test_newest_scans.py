"""The follower, the planner and the avoidance node read their scans newest-only."""

from __future__ import annotations

import pytest
from rclpy.qos import HistoryPolicy, ReliabilityPolicy
from ros_rig import measured_robot

from dharma_navigation.obstacle_avoidance_node import ObstacleAvoidanceNode
from dharma_navigation.path_follower_node import PathFollowerNode
from dharma_navigation.planner_node import PlannerNode

SCANS = [
    (PathFollowerNode, '/perception/safety_scan'),
    (PlannerNode, '/perception/safety_scan'),
    (ObstacleAvoidanceNode, '/perception/sector_scan'),
]


@pytest.mark.parametrize(('node_type', 'topic'), SCANS, ids=lambda x: getattr(x, '__name__', x))
def test_scans_keep_only_the_newest(ros, node_type, topic):
    # A callback that falls behind takes the newest scan next, not one a queue made old.
    node = node_type(parameter_overrides=measured_robot())
    try:
        found = [s for s in node.subscriptions if s.topic_name == topic]
        assert len(found) == 1
        qos = found[0].qos_profile
        assert (qos.depth, qos.history) == (1, HistoryPolicy.KEEP_LAST)
        assert qos.reliability == ReliabilityPolicy.BEST_EFFORT  # matches every publisher
    finally:
        node.destroy_node()
