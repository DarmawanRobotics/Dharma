"""The stack's parameters for the simulated robot (config/stack.yaml) match what it publishes."""

from __future__ import annotations

from fnmatch import fnmatchcase
from pathlib import Path

import pytest
import yaml

from dharma_sim.core.dock import DOCK_SERVICES
from dharma_sim.core.interfaces import interfaces
from dharma_sim.utils.files import STACK_FILE
from dharma_utils.robot.sensors import Sensors

CONFIG = Path(__file__).resolve().parents[2] / 'config'


def section(node: str) -> dict:
    """Return the ros__parameters of a node section of the stack file, keyed '/**/<node>'."""
    data = yaml.safe_load((CONFIG / STACK_FILE).read_text(encoding='utf-8'))
    return data[f'/**/{node}']['ros__parameters']


def value(node: str, name: str):
    """Return one parameter of a node section by its dotted name, nested or written dotted."""
    return value_in(section(node), name)


def value_in(params: dict, name: str):
    """Return a dotted name from nested parameters ('a.b': {'a': {'b': ...}} or {'a.b': ...})."""
    head, _, rest = name.partition('.')
    return params[name] if name in params or not rest else value_in(params[head], rest)


@pytest.fixture
def published(robot, sim_config):
    """Return the topics and frames sim_robot_node publishes for the simulated robot."""
    return interfaces(sim_config, robot, Sensors(), driver_given=False)


def test_every_section_is_keyed_for_any_namespace():
    """H10: a node section is '/**/<node>', so the stack finds it under a namespace too."""
    data = yaml.safe_load((CONFIG / STACK_FILE).read_text(encoding='utf-8'))
    assert data
    assert all(key.startswith('/**/') for key in data)


def test_perception_reads_the_simulated_cloud(sim_config):
    """The simulator publishes a PointCloud2, no Livox CustomMsg, from its LiDAR frame."""
    assert value('lidar_sector_node', 'input.type') == 'pointcloud2'
    assert value('lidar_sector_node', 'input.frame') == sim_config.lidar.frame


def test_health_watches_the_simulated_estimator_outputs(published):
    """The health monitor watches the cloud and the odometry the simulator publishes."""
    health = section('health_monitor_node')
    watched = [entry.split(':')[0] for entry in health['sensors']['topics']]
    assert watched == [published.cloud_topic, published.lio_topic]  # relative, as the sim's
    assert health['clock.enabled'] is False  # the simulator runs on this computer's clock


def test_health_slows_down_on_a_late_estimator_output_in_any_namespace(published):
    """A sensor rule matches the resolved name (sensor:/<ns>/<topic>), with or without a ns."""
    rules = [r.rpartition('=') for r in section('health_monitor_node')['degradation']['rules']]
    for topic in (published.cloud_topic, published.lio_topic):
        for name in (f'/{topic}', f'/r1/{topic}', f'/fleet/r1/{topic}'):
            scales = [float(s) for p, _, s in rules if fnmatchcase(f'sensor:{name}', p)]
            assert scales and min(scales) == 0.5, name
    assert ('tf:*', '=', '0.5') in rules


def test_docking_uses_the_simulated_dock_station():
    """The dock distance is the world's; the hooks are the simulator's dock services."""
    world = yaml.safe_load((CONFIG / 'worlds' / 'mall_loop.yaml').read_text(encoding='utf-8'))
    docking = section('docking_node')
    assert docking['goal.distance'] == world['dock']['distance']
    hooks = {group: docking[f'hooks.{group}'] for group in DOCK_SERVICES}
    assert hooks == {group: [service] for group, service in DOCK_SERVICES.items()}
    assert docking['charge.confirm_timeout_sec'] == 30.0  # its battery reports charging


def test_dock_services_are_relative():
    """The simulator serves sim/<name> in its namespace, so the hooks name them relative."""
    assert set(DOCK_SERVICES) == {'engage', 'start_charge', 'stop_charge', 'release'}
    assert all(s.startswith('sim/') for s in DOCK_SERVICES.values())


def test_odometry_monitor_restarts_as_the_simulated_estimator():
    """The simulated odometry restarts like FAST-LIO."""
    # the simulated odometry starts over at the identity pose, as FAST-LIO (scenario restarts)
    assert value('odometry_monitor_node', 'restart.at_origin') is True
    assert value('odometry_monitor_node', 'restart.after_gap') is False


ESTIMATOR_NAMES = [
    ('lidar_sector_node', 'input.pointcloud_topic'),
    ('localization_node', 'lio_odom_frame'),
    ('localization_node', 'lio_body_frame'),
    ('localization_node', 'imu_frame'),
    ('localization_node', 'leveling.imu_topic'),
    ('localization_node', 'scan_match.cloud_topic'),
    ('grid_mapper_node', 'cloud_topic'),
    ('odometry_monitor_node', 'odom_topic'),
    ('odometry_monitor_node', 'imu_topic'),
]


@pytest.mark.parametrize(('node', 'name'), ESTIMATOR_NAMES)
def test_the_estimator_names_are_left_to_the_bringup(node, name):
    """dharma_bringup's sim() derives them from the robot file: this file names none."""
    data = yaml.safe_load((CONFIG / STACK_FILE).read_text(encoding='utf-8'))
    params = data.get(f'/**/{node}', {}).get('ros__parameters', {})
    with pytest.raises(KeyError):
        value_in(params, name)
