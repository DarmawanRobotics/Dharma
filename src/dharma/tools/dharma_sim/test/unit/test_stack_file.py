"""The stack's parameters for the simulated robot (config/stack.yaml) match what it publishes."""

from __future__ import annotations

from fnmatch import fnmatchcase
from pathlib import Path

import yaml

from dharma_sim.core.dock import DOCK_SERVICES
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
