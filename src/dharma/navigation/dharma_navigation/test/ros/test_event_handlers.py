"""The inputs of the moving nodes have no QoS event handlers (they busy-wake the executor)."""

from __future__ import annotations

from pathlib import Path

import pytest
from rclpy.parameter import Parameter
from ros_rig import measured_robot
from test_path_follower_node import start_rig

from dharma_navigation.docking_node import DockingNode
from dharma_navigation.obstacle_avoidance_node import ObstacleAvoidanceNode
from dharma_navigation.path_follower_node import PathFollowerNode
from dharma_navigation.path_loader_node import PathLoaderNode
from dharma_navigation.planner_node import PlannerNode

NODES = [DockingNode, ObstacleAvoidanceNode, PathFollowerNode, PathLoaderNode, PlannerNode]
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
SENSORS = (
    '/perception/safety_scan',
    '/perception/safety_moving',
    '/perception/safety_unseen',
    '/navigation/avoidance',
    '/odom',
)


def topic_of(subscription) -> str:
    return getattr(subscription, 'topic_name', None) or subscription.topic


@pytest.mark.parametrize('node_type', NODES, ids=lambda t: t.__name__)
def test_inputs_have_no_qos_event_handlers(ros, node_type):
    # On Jazzy a matched input with event handlers wakes the executor thousands of times a second.
    node = node_type(parameter_overrides=measured_robot())
    try:
        assert not [topic_of(s) for s in node.subscriptions if s.event_handlers]
    finally:
        node.destroy_node()


@pytest.mark.parametrize('node_type', [DockingNode], ids=lambda t: t.__name__)
def test_inputs_stay_in_the_state_group(ros, node_type):
    node = node_type(parameter_overrides=measured_robot())
    try:
        assert set(INPUTS[node_type]) <= {topic_of(s) for s in node.subscriptions}
        state = {s.callback_group for s in node.subscriptions}
        assert len(state) == 1
        assert state != {node.default_callback_group}
    finally:
        node.destroy_node()


def test_the_follower_tick_and_sensor_inputs_have_groups_of_their_own(ros):
    # A due timer goes before every subscription of its group: in one group with the inputs,
    # ticks that overran their period kept the safety scan waiting until it was stale.
    rules = [
        Parameter('safety.static_enabled', value=True),
        Parameter('known_free.enabled', value=True),
    ]
    node = PathFollowerNode(parameter_overrides=measured_robot() + rules)
    try:
        group = {topic_of(s): s.callback_group for s in node.subscriptions}
        assert set(INPUTS[PathFollowerNode]) | set(SENSORS) <= set(group)
        sensors = {group[t] for t in SENSORS}
        state = {group[t] for t in INPUTS[PathFollowerNode] if t not in SENSORS}
        ticks = {t.callback_group for t in node.timers} - {node.default_callback_group}
        assert len(sensors) == len(state) == len(ticks) == 1
        assert len(sensors | state | ticks | {node.default_callback_group}) == 4
    finally:
        node.destroy_node()


def test_the_test_rigs_record_without_qos_event_handlers():
    # A recorder spun next to the node under test busy-wakes the same executor and delays its TF.
    here = Path(__file__).parent
    noisy = [
        source.name
        for source in sorted(here.glob('*.py'))
        if source.name not in ('ros_rig.py', Path(__file__).name)
        if 'create_subscription(' in source.read_text()
    ]
    assert not noisy, 'use dharma_utils.testing.Collector or ros_rig.listen: ' + ', '.join(noisy)


def test_the_follower_rig_records_without_qos_event_handlers(ros):
    follower, world, _, _, spinner = start_rig('follower_world_quiet')
    try:
        assert world.node.subscriptions
        assert not [topic_of(s) for s in world.node.subscriptions if s.event_handlers]
    finally:
        spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()
