"""The mux reads perception/safety_scan newest-only: a busy moment never leaves it a queue."""

from __future__ import annotations

from mux_robot import measured_robot
import pytest
from rclpy.qos import HistoryPolicy, ReliabilityPolicy

from dharma_control.control_mux_node import ControlMuxNode
from dharma_utils.ros import compat


@pytest.fixture
def ros():
    compat.init()
    yield
    compat.try_shutdown()


def test_the_safety_scan_keeps_only_the_newest(ros):
    node = ControlMuxNode(parameter_overrides=measured_robot())
    try:
        found = [s for s in node.subscriptions if s.topic_name == '/perception/safety_scan']
        assert len(found) == 1
        qos = found[0].qos_profile
        assert (qos.depth, qos.history) == (1, HistoryPolicy.KEEP_LAST)
        assert qos.reliability == ReliabilityPolicy.BEST_EFFORT  # matches every publisher
    finally:
        node.destroy_node()
