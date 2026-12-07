"""The stack's parameters for the simulated robot (config/stack.yaml) match what it publishes."""

from __future__ import annotations

from pathlib import Path

import yaml

from dharma_sim.core.interfaces import LIO_CLOUD_TOPIC, LIO_ODOMETRY_TOPIC
from dharma_sim.utils.files import STACK_FILE

CONFIG = Path(__file__).resolve().parents[2] / 'config'


def section(node: str) -> dict:
    """Return the ros__parameters of a node section of the stack file, keyed '/**/<node>'."""
    data = yaml.safe_load((CONFIG / STACK_FILE).read_text(encoding='utf-8'))
    return data[f'/**/{node}']['ros__parameters']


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
    watched = [entry.split(':')[0].lstrip('/') for entry in health['sensors']['topics']]
    assert watched == [LIO_CLOUD_TOPIC, LIO_ODOMETRY_TOPIC]
    rules = health['degradation']['rules']
    assert all(f'sensor:/{topic}=0.5' in rules for topic in watched)
    assert health['clock.enabled'] is False  # the simulator runs on this computer's clock


def test_docking_uses_the_simulated_dock_station():
    """The dock distance is the world's; the hooks are the simulator's dock services."""
    world = yaml.safe_load((CONFIG / 'worlds' / 'mall_loop.yaml').read_text(encoding='utf-8'))
    docking = section('docking_node')
    assert docking['goal.distance'] == world['dock']['distance']
    names = ('engage', 'start_charge', 'stop_charge', 'release')
    assert {name: docking[f'hooks.{name}'] for name in names} == {
        'engage': ['/sim/sit'],
        'start_charge': ['/sim/charge/start'],
        'stop_charge': ['/sim/charge/stop'],
        'release': ['/sim/stand'],
    }
    assert docking['charge.confirm_timeout_sec'] == 30.0  # its battery reports charging
