"""sim() merges dharma_sim's config/stack.yaml under the product's files."""

from __future__ import annotations

from pathlib import Path

from launch.actions import GroupAction, IncludeLaunchDescription
import pytest
import stub_product
from test_launch import merged_parameters, robot, sim, text
from test_namespace import relative_outputs
import yaml

from dharma_bringup import bringup, launch_utils, params, stack
from dharma_utils.config import dotted

# dharma_sim's config/stack.yaml, shortened: '/**/<node>' keys; the estimator names (health's
# topics among them) are derived from the simulator's outputs, not in the file.
SIM_STACK = {
    '/**/lidar_sector_node': {'ros__parameters': {'input': {'type': 'pointcloud2'}}},
    f'/**/{stack.HEALTH_NODE}': {'ros__parameters': {'clock.enabled': False}},
    '/**/docking_node': {
        'ros__parameters': {
            'goal.distance': 0.75,
            'hooks.engage': ['sim/sit'],
            'hooks.release': ['sim/stand'],
        }
    },
}
# Health's topics derived from the simulator's outputs: the stub robot file names them absolute.
SIMULATED_OUTPUTS = ['/cloud_registered_body:5.0', '/Odometry:8.0']


@pytest.fixture
def sim_files(packages, monkeypatch):
    """Serve dharma_sim's stack file; write the product's sim.yaml or stack.yaml from test data."""
    written = {name: packages / name for name in ('sim.yaml', 'stack.yaml')}
    written['sim.yaml'].write_text('{}\n')
    served = launch_utils.share

    def share(package, *parts):
        target = written.get(parts[-1]) if parts[:-1] == ('config',) else None
        if package == stub_product.PRODUCT and target is not None and target.exists():
            return str(target)
        return served(package, *parts)

    monkeypatch.setattr(launch_utils, 'share', share)
    Path(launch_utils.share(*stub_product.SIM_STACK)).write_text(yaml.safe_dump(SIM_STACK))

    def write(data, name='sim.yaml'):
        written[name].write_text(yaml.safe_dump(data))

    return write


def values(actions, node: str) -> dict:
    """Return the parameters of a node as rcl reads the written file: dotted, the last one wins."""
    for group in (a for a in actions if isinstance(a, GroupAction)):
        for sub in group.get_sub_entities():
            if isinstance(sub, IncludeLaunchDescription):
                args = {text(k): text(v) for k, v in sub.launch_arguments}
                data = bringup.load_params(args['params_file'])
                section = data.get(f'{params.WILDCARD}/{node}', {})
                return dotted(section.get('ros__parameters', {}))
    raise AssertionError('no include')


def test_sim_reads_the_simulated_robots_stack_file(sim_files):
    actions = sim(docking='true')
    assert values(actions, 'lidar_sector_node')['input.type'] == 'pointcloud2'
    docking = values(actions, 'docking_node')
    assert docking['goal.distance'] == 0.75
    assert docking['hooks.engage'] == ['sim/sit']
    topics = values(actions, stack.HEALTH_NODE)['sensors.topics']
    assert topics[:2] == SIMULATED_OUTPUTS


def test_the_products_sim_file_wins_over_the_simulated_robots(sim_files):
    sim_files({'docking_node': {'ros__parameters': {'goal.distance': 0.6}}})
    docking = values(sim(docking='true'), 'docking_node')
    assert docking['goal.distance'] == 0.6
    assert docking['hooks.release'] == ['sim/stand']


def test_robot_does_not_read_the_simulated_robots_stack_file(sim_files):
    assert 'docking_node' not in merged_parameters(robot(docking='true'))


DOTTED = {'docking_node': {'ros__parameters': {'goal.distance': 1.0}}}
NESTED = {'docking_node': {'ros__parameters': {'goal': {'distance': 1.0}}}}


@pytest.mark.parametrize('product_stack', [DOTTED, NESTED], ids=['dotted', 'nested'])
def test_the_simulated_robots_file_wins_over_the_products_stack_file(sim_files, product_stack):
    sim_files(product_stack, 'stack.yaml')
    assert values(sim(docking='true'), 'docking_node')['goal.distance'] == 0.75


def test_a_nested_product_sim_file_wins_over_the_simulated_robots_dotted_names(sim_files):
    # rcl reads 'goal: {distance}' and 'goal.distance' as one parameter: the last one wins.
    sim_files(NESTED, 'stack.yaml')
    sim_files({'docking_node': {'ros__parameters': {'goal': {'distance': 0.6}}}})
    assert values(sim(docking='true'), 'docking_node')['goal.distance'] == 0.6


@pytest.mark.parametrize('relative', [False, True], ids=['absolute', 'relative'])
def test_under_stack_ns_health_watches_the_simulators_outputs_where_they_are(
    sim_files, tmp_path, relative
):
    # The simulator publishes its FAST-LIO outputs at the root under stack_ns (remapped when the
    # robot file leaves them relative): health must not resolve them to /<ns>/<name>.
    robot_params = relative_outputs(tmp_path) if relative else ''
    actions = sim(stack_ns='fleet/r1', robot_params=robot_params)
    topics = values(actions, stack.HEALTH_NODE)['sensors.topics']
    assert topics[:2] == ['/cloud_registered_body:5.0', '/Odometry:8.0']


def test_at_the_root_health_watches_the_simulators_outputs_as_named(sim_files):
    topics = values(sim(), stack.HEALTH_NODE)['sensors.topics']
    assert topics[:2] == SIMULATED_OUTPUTS
