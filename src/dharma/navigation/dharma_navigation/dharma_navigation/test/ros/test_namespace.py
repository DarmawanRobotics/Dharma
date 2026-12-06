"""A10: every node of the package runs under a namespace; only TF stays global."""

from __future__ import annotations

from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.expand_topic_name import expand_topic_name
from ros_rig import spin
from test_planner_node import room_map

from dharma_navigation.docking_node import DockingNode
from dharma_navigation.obstacle_avoidance_node import ObstacleAvoidanceNode
from dharma_navigation.path_follower_node import PathFollowerNode
from dharma_navigation.path_loader_node import PathLoaderNode
from dharma_navigation.planner_node import PlannerNode
from dharma_utils.ros import LATCHED
from dharma_utils.testing import wait_for

NS = '/robot1'
GLOBAL = {'/tf', '/tf_static', '/rosout', '/parameter_events'}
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
    node = kind(namespace=NS)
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
