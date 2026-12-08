"""A10: every node of the package runs under a namespace; only TF stays global."""

from __future__ import annotations

from dataclasses import fields
from pathlib import Path
import re

from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.expand_topic_name import expand_topic_name
from rclpy.parameter import Parameter
from ros_rig import measured_robot, spin
from test_planner_node import room_map

from dharma_navigation.core.config.docking import DockHookConfig
from dharma_navigation.docking_node import DockingNode
from dharma_navigation.obstacle_avoidance_node import ObstacleAvoidanceNode
from dharma_navigation.path_follower_node import PathFollowerNode
from dharma_navigation.path_loader_node import PathLoaderNode
from dharma_navigation.planner_node import PlannerNode
from dharma_utils.config.spec import SPEC_KEY
from dharma_utils.ros import LATCHED
from dharma_utils.testing import wait_for

NS = '/robot1'
GLOBAL = {'/tf', '/tf_static', '/rosout', '/parameter_events'}
# A namespaced robot's driver runs under its namespace too: docking_node reads its charge_state.
DRIVER = [Parameter('robot.driver.namespace', value=f'{NS.strip("/")}/robot')]
NODES = [PlannerNode, PathFollowerNode, PathLoaderNode, ObstacleAvoidanceNode, DockingNode]


def names(node) -> set[str]:
    """Every resolved topic and service name the node opened itself."""
    topics = [(e, 'topic_name', 'topic') for e in [*node.subscriptions, *node.publishers]]
    services = [(e, 'service_name', 'srv_name') for e in [*node.services, *node.clients]]
    return {_resolved(node, *entry) for entry in topics + services}


def _resolved(node, entity, resolved: str, given: str) -> str:
    """The resolved name (older rclpy keeps only the name as given)."""
    name = getattr(entity, resolved, None)
    return name or expand_topic_name(getattr(entity, given), node.get_name(), node.get_namespace())


@pytest.mark.parametrize('kind', NODES, ids=lambda k: k.__name__)
def test_every_name_resolves_under_the_namespace(ros, kind):
    node = kind(namespace=NS, parameter_overrides=measured_robot() + DRIVER)
    try:
        opened = names(node) - GLOBAL
        assert opened, 'no topics or services found'
        outside = sorted(n for n in opened if not n.startswith(NS + '/'))
        assert not outside, f'absolute names: {outside}'
    finally:
        node.destroy_node()


def test_planner_reads_the_map_of_its_namespace(ros):
    planner = PlannerNode(namespace=NS)
    other = rclpy.create_node('namespace_map_source')
    spinner = spin(planner, other, threads=2)
    try:
        other.create_publisher(OccupancyGrid, '/map', LATCHED).publish(room_map())
        assert not wait_for(lambda: planner.grid is not None, 1.0), 'read the root /map'
        other.create_publisher(OccupancyGrid, NS + '/map', LATCHED).publish(room_map())
        assert wait_for(lambda: planner.grid is not None, 5.0), f'no map on {NS}/map'
    finally:
        spinner.stop()
        planner.destroy_node()
        other.destroy_node()


def test_hook_examples_are_relative_names():
    """An absolute example name makes two robots that copy it call each other's hooks."""
    docs = [f.metadata[SPEC_KEY].doc for f in fields(DockHookConfig)]
    assert not [d for d in docs if 'e.g. /' in d]
    text = (Path(__file__).parents[2] / 'config' / 'navigation_params.yaml').read_text()
    comments = [line for line in text.splitlines() if line.strip().startswith('#')]
    assert not [line for line in comments if re.search(r'hooks\.\w+: \[/', line)]
