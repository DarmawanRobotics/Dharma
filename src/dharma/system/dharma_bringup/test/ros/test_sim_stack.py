"""sim() merges dharma_sim's config/stack.yaml under the product's files."""

from __future__ import annotations

from pathlib import Path

import pytest
import stub_product
from test_launch import merged_parameters, robot, sim
import yaml

from dharma_bringup import launch_utils, stack

# dharma_sim's config/stack.yaml, shortened: '/**/<node>' keys, relative names.
SIM_STACK = {
    '/**/lidar_sector_node': {'ros__parameters': {'input': {'type': 'pointcloud2'}}},
    f'/**/{stack.HEALTH_NODE}': {
        'ros__parameters': {'sensors': {'topics': ['cloud_registered_body:5.0', 'Odometry:8.0']}}
    },
    '/**/docking_node': {
        'ros__parameters': {
            'goal.distance': 0.75,
            'hooks.engage': ['sim/sit'],
            'hooks.release': ['sim/stand'],
        }
    },
}


@pytest.fixture
def sim_files(packages, monkeypatch):
    """Serve dharma_sim's stack file and write the product's sim.yaml from the test's data."""
    product_sim = packages / 'sim.yaml'
    product_sim.write_text('{}\n')
    served = launch_utils.share

    def share(package, *parts):
        if package == stub_product.PRODUCT and parts == ('config', 'sim.yaml'):
            return str(product_sim)
        return served(package, *parts)

    monkeypatch.setattr(launch_utils, 'share', share)
    Path(launch_utils.share(*stub_product.SIM_STACK)).write_text(yaml.safe_dump(SIM_STACK))
    return lambda data: product_sim.write_text(yaml.safe_dump(data))


def values(actions, node: str) -> dict:
    """Return the merged parameters of a node."""
    return merged_parameters(actions).get(node, {}).get('ros__parameters', {})


def test_sim_reads_the_simulated_robots_stack_file(sim_files):
    actions = sim(docking='true')
    assert values(actions, 'lidar_sector_node')['input']['type'] == 'pointcloud2'
    docking = values(actions, 'docking_node')
    assert docking['goal.distance'] == 0.75
    assert docking['hooks.engage'] == ['sim/sit']
    topics = values(actions, stack.HEALTH_NODE)['sensors']['topics']
    assert topics[:2] == ['cloud_registered_body:5.0', 'Odometry:8.0']


def test_the_products_sim_file_wins_over_the_simulated_robots(sim_files):
    sim_files({'docking_node': {'ros__parameters': {'goal.distance': 0.6}}})
    docking = values(sim(docking='true'), 'docking_node')
    assert docking['goal.distance'] == 0.6
    assert docking['hooks.release'] == ['sim/stand']


def test_robot_does_not_read_the_simulated_robots_stack_file(sim_files):
    assert 'docking_node' not in merged_parameters(robot(docking='true'))
