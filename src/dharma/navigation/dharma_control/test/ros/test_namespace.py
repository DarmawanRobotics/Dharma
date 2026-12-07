"""A10: the mux runs under a namespace; only TF and the ROS internals stay global."""

from __future__ import annotations

from mux_robot import measured_robot
from rclpy.expand_topic_name import expand_topic_name

from dharma_control.control_mux_node import ControlMuxNode
from dharma_utils.ros import compat

NS = '/robot1'
GLOBAL = {'/tf', '/tf_static', '/rosout', '/parameter_events'}


def _resolved(node, entity, resolved: str, given: str) -> str:
    """The resolved name (older rclpy keeps only the name as given)."""
    name = getattr(entity, resolved, None)
    return name or expand_topic_name(getattr(entity, given), node.get_name(), node.get_namespace())


def test_every_name_of_the_mux_resolves_under_the_namespace():
    compat.init()
    node = ControlMuxNode(namespace=NS, parameter_overrides=measured_robot())
    try:
        topics = [(e, 'topic_name', 'topic') for e in [*node.subscriptions, *node.publishers]]
        services = [(e, 'service_name', 'srv_name') for e in [*node.services, *node.clients]]
        opened = {_resolved(node, *entry) for entry in topics + services} - GLOBAL
        assert NS + '/cmd_vel' in opened and NS + '/control/nav_cmd_vel' in opened
        outside = sorted(n for n in opened if not n.startswith(NS + '/'))
        assert not outside, f'absolute names: {outside}'
    finally:
        node.destroy_node()
        compat.try_shutdown()
