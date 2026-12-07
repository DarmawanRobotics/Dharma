"""The stack's parameters for the simulated robot (config/stack.yaml) match what it publishes."""

from __future__ import annotations

from fnmatch import fnmatchcase
from pathlib import Path

import pytest
import yaml

from dharma_sim.core.config import SimConfig
from dharma_sim.core.dock import DOCK_SERVICES
from dharma_sim.core.interfaces import LIO_CLOUD_TOPIC, LIO_ODOMETRY_TOPIC, interfaces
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
def published(robot):
    """Return the topics and frames sim_robot_node publishes for the simulated robot."""
    return interfaces(SimConfig(), robot, Sensors(), driver_given=False)


def test_every_section_is_keyed_for_any_namespace():
    """H10: a node section is '/**/<node>', so the stack finds it under a namespace too."""
    data = yaml.safe_load((CONFIG / STACK_FILE).read_text(encoding='utf-8'))
    assert data
    assert all(key.startswith('/**/') for key in data)


def test_perception_reads_the_simulated_cloud():
    """The simulator publishes a PointCloud2, no Livox CustomMsg."""
    assert section('lidar_sector_node')['input']['type'] == 'pointcloud2'


def test_health_watches_the_simulated_estimator_outputs():
    """The health monitor watches the cloud and the odometry the simulator publishes."""
    health = section('health_monitor_node')
    watched = [entry.split(':')[0] for entry in health['sensors']['topics']]
    assert watched == [LIO_CLOUD_TOPIC, LIO_ODOMETRY_TOPIC]  # relative, as the simulator's
    assert health['clock.enabled'] is False  # the simulator runs on this computer's clock


def test_health_slows_down_on_a_late_estimator_output_in_any_namespace():
    """A sensor rule matches the resolved name (sensor:/<ns>/<topic>), with or without a ns."""
    rules = [r.rpartition('=') for r in section('health_monitor_node')['degradation']['rules']]
    for topic in (LIO_CLOUD_TOPIC, LIO_ODOMETRY_TOPIC):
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


def test_localization_bridges_the_simulated_estimator(published):
    """L3: the package names no estimator frame or IMU; the simulated robot's are set here."""
    assert value('localization_node', 'lio_odom_frame') == published.world_frame
    assert value('localization_node', 'lio_body_frame') == published.body_frame
    assert value('localization_node', 'imu_frame') == published.imu_frame
    assert value('localization_node', 'leveling.imu_topic') == published.imu_topic
    assert value('localization_node', 'scan_match.cloud_topic') == published.cloud_topic


def test_mapping_integrates_the_simulated_cloud(published):
    """M2: grid_mapper_node has no cloud topic by default; the simulator's is set here."""
    assert value('grid_mapper_node', 'cloud_topic') == published.cloud_topic


def test_odometry_monitor_watches_the_simulated_estimator(published):
    """O2: no odometry or IMU topic by default; the simulator's FAST-LIO-like outputs are set."""
    assert value('odometry_monitor_node', 'odom_topic') == published.lio_topic
    assert value('odometry_monitor_node', 'imu_topic') == published.imu_topic
    # the simulated odometry starts over at the identity pose, as FAST-LIO (scenario restarts)
    assert value('odometry_monitor_node', 'restart.at_origin') is True
    assert value('odometry_monitor_node', 'restart.after_gap') is False


@pytest.mark.parametrize(
    ('node', 'name'),
    [
        ('localization_node', 'leveling.imu_topic'),
        ('localization_node', 'scan_match.cloud_topic'),
        ('grid_mapper_node', 'cloud_topic'),
        ('odometry_monitor_node', 'odom_topic'),
        ('odometry_monitor_node', 'imu_topic'),
    ],
)
def test_estimator_topics_are_relative(node, name):
    """As the simulator's: in a namespace a node resolves them to /<namespace>/<name>."""
    assert not value(node, name).startswith('/')
