"""The package defaults reach every node also when it runs under a namespace."""

from __future__ import annotations

from pathlib import Path

import pytest
import rclpy
import yaml

from dharma_utils.ros import compat
import dharma_utils.ros.launch as dl

ROOT = Path(__file__).resolve().parents[2]
DEFAULTS = ROOT / 'config' / 'mapping_params.yaml'
NODES = ('grid_mapper_node', 'site_manager_node', 'route_recorder_node')


def flat(values: dict, prefix: str = '') -> dict:
    """Return nested parameters as dotted names."""
    out = {}
    for key, value in values.items():
        if isinstance(value, dict):
            out.update(flat(value, f'{prefix}{key}.'))
        else:
            out[f'{prefix}{key}'] = value
    return out


def section(node: str) -> dict:
    """Return the parameters the defaults file gives node, whatever its key."""
    data = yaml.safe_load(DEFAULTS.read_text())
    keys = [key for key in data if key.rstrip('/').split('/')[-1] == node]
    assert len(keys) == 1, f'{node}: one section expected, got {keys}'
    return flat(data[keys[0]]['ros__parameters'])


def test_every_node_section_matches_any_namespace():
    """H10: a section keyed '<node>' misses '/robot1/<node>'; '/**/<node>' matches both."""
    data = yaml.safe_load(DEFAULTS.read_text())
    assert sorted(data) == sorted(f'/**/{node}' for node in NODES)


@pytest.mark.parametrize('node', NODES)
@pytest.mark.parametrize('namespace', ['/', '/robot1'])
def test_a_node_reads_its_defaults(node, namespace):
    """The file as the launch hands it over (on Foxy a copy under full names) reaches node."""
    expected = section(node)
    defaults = dl.defaults_file(str(DEFAULTS), namespace)
    compat.init()
    try:
        probe = rclpy.create_node(
            node,
            namespace=namespace,
            cli_args=['--ros-args', '--params-file', defaults],
            automatically_declare_parameters_from_overrides=True,
        )
        try:
            read = {name: probe.get_parameter(name).value for name in expected}
        finally:
            probe.destroy_node()
    finally:
        compat.try_shutdown()
    assert read == expected
