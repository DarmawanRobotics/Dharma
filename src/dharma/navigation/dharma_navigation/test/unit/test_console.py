from __future__ import annotations

from dharma_navigation.console import nodes
from dharma_utils.config import build


def test_console_lists_every_node_with_valid_defaults():
    data = nodes()
    assert {n['node'] for n in data['nodes']} == {
        'planner_node',
        'path_loader_node',
        'path_follower_node',
        'obstacle_avoidance_node',
        'docking_node',
    }
    for node in data['nodes']:
        for cls, prefix in node['configs']:
            build(cls, {}, prefix)
    follower = next(n for n in data['nodes'] if n['node'] == 'path_follower_node')
    assert 'holonomic.' in {prefix for _, prefix in follower['configs']}
