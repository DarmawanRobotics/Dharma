"""Topic names on every distro: resolution without Node.resolve_topic_name, TF on /tf."""

from __future__ import annotations

import pytest
import rclpy
from tf2_ros import Buffer, TransformListener

from dharma_health.utils.names import listen_to_global_tf, topic_resolver
from dharma_utils.ros import compat


@pytest.fixture
def node():
    compat.init()
    n = rclpy.create_node('names_probe', namespace='/health_names')
    yield n
    n.destroy_node()
    compat.try_shutdown()


def test_relative_and_private_topics_resolve_in_the_namespace(node):
    resolve = topic_resolver(node)
    assert resolve('cloud') == '/health_names/cloud'
    assert resolve('/abs/cloud') == '/abs/cloud'
    assert resolve('~/out') == '/health_names/names_probe/out'


def test_a_namespaced_listener_hears_the_global_tf_topics(node):
    listener = TransformListener(Buffer(), node)
    listen_to_global_tf(node, listener)
    assert listener.tf_sub.topic_name == '/tf'
    assert listener.tf_static_sub.topic_name == '/tf_static'
    topics = {s.topic_name for s in node.subscriptions}
    assert {'/tf', '/tf_static'} <= topics
    assert '/health_names/tf' not in topics
    assert listen_to_global_tf(node, listener) == []  # nothing left to move
