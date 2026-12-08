"""The node sections of the package's config files reach their node under any namespace."""

from __future__ import annotations

from pathlib import Path

import pytest
import rclpy
import yaml

from dharma_utils.ros import compat
import dharma_utils.ros.launch as dl

ROOT = Path(__file__).resolve().parents[2]
FILES = ('odometry_params.yaml', 'estimators/fast_lio.yaml', 'presets/fast_lio.yaml')
NOT_NODES = ('preset', '/**')  # the bringup's section and the values shared by every node
NAMESPACE = 'robot1'


def flat(values: dict, prefix: str = '') -> dict:
    """Return a nested parameter dict as {dotted name: value}."""
    out = {}
    for key, value in values.items():
        name = f'{prefix}{key}'
        out.update(flat(value, f'{name}.') if isinstance(value, dict) else {name: value})
    return out


def node_sections() -> list[tuple[str, str, dict]]:
    """Return (file, node name, {name: value}) for every node section of the config files."""
    found = []
    for name in FILES:
        data = yaml.safe_load((ROOT / 'config' / name).read_text())
        for key, section in data.items():
            if key not in NOT_NODES:
                node = key.rsplit('/', 1)[-1]
                found.append((name, node, flat(section['ros__parameters'])))
    return found


def read(node: str, file: str, names: list[str]) -> dict:
    """Return the values a node named node in /robot1 is given by the params file."""
    compat.init()
    try:
        probe = rclpy.create_node(
            node,
            namespace=NAMESPACE,
            cli_args=['--ros-args', '--params-file', file],
            automatically_declare_parameters_from_overrides=True,
        )
        found = {n: probe.get_parameter(n).value for n in names if probe.has_parameter(n)}
        probe.destroy_node()
        return found
    finally:
        compat.try_shutdown()


@pytest.mark.parametrize('wildcard', [True, False], ids=['galactic+', 'foxy'])
@pytest.mark.parametrize(('file', 'node', 'values'), node_sections())
def test_a_node_in_a_namespace_reads_its_section(monkeypatch, file, node, values, wildcard):
    """The stack runs under a namespace with the package's files, as a launch passes them."""
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', wildcard and dl.WILDCARD_SECTIONS)
    given = dl.defaults_file(str(ROOT / 'config' / file), NAMESPACE)
    assert read(node, given, list(values)) == values


def test_every_node_section_is_found():
    """Guard: the parametrized test above covers the package's nodes."""
    nodes = {(file, node) for file, node, _ in node_sections()}
    assert nodes == {
        ('odometry_params.yaml', 'odometry_gate'),
        ('odometry_params.yaml', 'odometry_monitor_node'),
        ('estimators/fast_lio.yaml', 'fastlio_mapping_node'),
        ('presets/fast_lio.yaml', 'odometry_monitor_node'),
    }
