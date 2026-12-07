"""The robot file a launch reads: the product's, or the simulated robot's on the simulator."""

from __future__ import annotations

from pathlib import Path

import pytest
from stub_product import PRODUCT, PRODUCT_ROOT
import yaml

from dharma_bringup import bringup, launch_utils, stack


@pytest.fixture
def shares(tmp_path, monkeypatch):
    """Serve the stub product, dharma_sim's robot and stack files and dharma_health's defaults."""
    simulated = tmp_path / 'dharma_sim' / 'robot.yaml'
    simulated.parent.mkdir()
    simulated.write_text((PRODUCT_ROOT / 'config' / 'robot.yaml').read_text())
    health = tmp_path / 'health_params.yaml'
    health.write_text(yaml.safe_dump({stack.HEALTH_NODE: {'ros__parameters': {}}}))
    simulated_stack = tmp_path / 'dharma_sim' / 'stack.yaml'
    simulated_stack.write_text('{}\n')
    served = {
        (stack.SIM[0], 'config', 'robot.yaml'): simulated,
        (stack.SIM[0], 'config', 'stack.yaml'): simulated_stack,
        (stack.COMPONENTS['health'][0], 'config', 'health_params.yaml'): health,
    }

    def share(package, *path):
        if package == PRODUCT:
            return str(PRODUCT_ROOT.joinpath(*path))
        return str(served.get((package, *path), tmp_path / package / Path(*path)))

    monkeypatch.setattr(launch_utils, 'share', share)
    return served


def arguments(**values):
    """Return arg(name) -> the declared default of robot() or the given value."""
    defaults = {name: default for name, (_, default, _) in launch_utils.ARGUMENTS.items()}
    return {**defaults, 'robot_params': '', **values}.__getitem__


def test_sim_without_robot_params_takes_the_simulated_robot(shares):
    options, _, _ = launch_utils.resolve(arguments(), PRODUCT, sim=True)
    assert options.robot_params == str(shares[(stack.SIM[0], 'config', 'robot.yaml')])
    assert "dharma_sim's simulated robot" in launch_utils.ARGUMENTS['robot_params'][2]


def test_robot_without_robot_params_takes_the_product_file(shares):
    options, _, _ = launch_utils.resolve(arguments(), PRODUCT)
    assert options.robot_params == str(PRODUCT_ROOT / 'config' / 'robot.yaml')


def test_a_robot_file_without_measured_fields_stops_the_launch(shares, tmp_path):
    unmeasured = tmp_path / 'robot.yaml'
    unmeasured.write_text(yaml.safe_dump({'/**': {'ros__parameters': {'robot': {'name': 'r'}}}}))
    for sim in (False, True):
        with pytest.raises(bringup.BringupError, match='measured') as error:
            launch_utils.resolve(arguments(robot_params=str(unmeasured)), PRODUCT, sim=sim)
        assert 'robot.limits.max_decel' in str(error.value)


def test_sim_lays_the_estimator_names_between_dharma_sims_and_the_products_files(shares):
    # dharma_sim's stack.yaml names none; the product's sim.yaml still wins over the derived ones.
    shares[(stack.SIM[0], 'config', 'stack.yaml')].write_text(
        yaml.safe_dump({'/**/grid_mapper_node': {'ros__parameters': {'cloud_topic': '/old'}}})
    )
    seen = []

    def estimator(robot_params, data):
        seen.append(robot_params)
        return {
            'grid_mapper_node': {'ros__parameters': {'cloud_topic': '/derived'}},
            'lidar_sector_node': {'ros__parameters': {'input.type': 'x', 'input.frame': 'f'}},
        }

    options, _, _ = launch_utils.resolve(arguments(), PRODUCT, sim=True, estimator=estimator)
    written = bringup.merge_files([options.params_file])
    assert seen == [str(shares[(stack.SIM[0], 'config', 'robot.yaml')])]
    assert written['grid_mapper_node']['ros__parameters'] == {'cloud_topic': '/derived'}
    sector = written['lidar_sector_node']['ros__parameters']['input']
    assert sector == {'type': 'pointcloud2', 'frame': 'f'}  # the product's sim.yaml sets type
