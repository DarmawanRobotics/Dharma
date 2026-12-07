from __future__ import annotations

from dharma_control.console import nodes
from dharma_utils.config import build


def test_console_lists_the_mux_with_valid_defaults():
    data = nodes()
    (node,) = data['nodes']
    assert node['node'] == 'control_mux_node'
    for cls, prefix in node['configs']:
        build(cls, {}, prefix)


def test_console_lists_the_turn_margin_of_the_mux():
    (node,) = nodes()['nodes']
    assert 'blind.' in [prefix for _, prefix in node['configs']]
