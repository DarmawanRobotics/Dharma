"""The inputs of the moving nodes have no QoS event handlers (they busy-wake the executor)."""

from __future__ import annotations

import pytest
from ros_rig import measured_robot

from dharma_navigation.docking_node import DockingNode
from dharma_navigation.obstacle_avoidance_node import ObstacleAvoidanceNode
from dharma_navigation.path_follower_node import PathFollowerNode

INPUTS = {
    PathFollowerNode: (
        '/navigation/waypoints',
        '/perception/safety_scan',
        '/navigation/avoidance',
        '/control/status',
        '/localization/status',
        '/battery',
        '/odom',
    ),
    DockingNode: ('/control/status', '/battery', '/site/tags'),
    ObstacleAvoidanceNode: ('/perception/sector_scan', '/control/nav_cmd_vel'),
}


@pytest.mark.parametrize('node_type', list(INPUTS), ids=lambda t: t.__name__)
def test_inputs_have_no_qos_event_handlers(ros, node_type):
    # On Jazzy a matched input with event handlers wakes the executor thousands of times a second.
    node = node_type(parameter_overrides=measured_robot())
    try:
        handlers = {
            getattr(s, 'topic_name', None) or s.topic: s.event_handlers for s in node.subscriptions
        }
        for topic in INPUTS[node_type]:
            assert not handlers[topic], topic
    finally:
        node.destroy_node()


@pytest.mark.parametrize('node_type', [PathFollowerNode, DockingNode], ids=lambda t: t.__name__)
def test_inputs_stay_in_the_state_group(ros, node_type):
    node = node_type(parameter_overrides=measured_robot())
    try:
        groups = {
            getattr(s, 'topic_name', None) or s.topic: s.callback_group for s in node.subscriptions
        }
        state = {groups[topic] for topic in INPUTS[node_type]}
        assert len(state) == 1
        assert state != {node.default_callback_group}
    finally:
        node.destroy_node()
