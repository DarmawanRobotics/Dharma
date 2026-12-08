"""The robot computer's load in state.health: read in a session only, its period set live."""

from __future__ import annotations

import time

import pytest
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from rig import Rig

from dharma_bridge.core.state import Load
from dharma_utils.testing import wait_for

PERIOD = 'telemetry.load_period_sec'
ZONES = 'telemetry.load_thermal_zones'
FIGURES = {'cpu', 'gpu', 'ram', 'ram_used', 'ram_total', 'temp'}


class Reader:
    """A LoadReader that counts its reads and gives the same figures each time."""

    def __init__(self):
        self.reads = 0

    def read(self) -> Load:
        self.reads += 1
        return Load(cpu=12.34, ram=56.78, ram_used=9.01, ram_total=15.32, temp=48.06)

    def reset(self):
        pass

    def close(self):
        pass


def bridge(request, tmp_path, *overrides) -> Rig:
    """A bridge that reads the load every 0.5 s; a silent handheld keeps its session 30 s."""
    params = [Parameter(PERIOD, value=0.5), Parameter('link.session_timeout_sec', value=30.0)]
    return Rig(f'l{abs(hash(request.node.name)) % 10**8}', tmp_path, [*params, *overrides])


@pytest.fixture
def sampled(ros, request, tmp_path):
    """The bridge above, closed after the test."""
    made = bridge(request, tmp_path)
    yield made
    made.close()


def counting(rig) -> Reader:
    """Put a counting reader in place of the node's own, which is closed."""
    sampler = rig.node._load
    sampler.reader.close()
    sampler.reader = Reader()
    return sampler.reader


def set_period(rig, value: float):
    """Set the period as ros2 param set does: through the node's set_parameters service."""
    with rig.paused():
        client = rig.helper.create_client(SetParameters, f'{rig.ns}/bridge_node/set_parameters')
    request = SetParameters.Request(parameters=[Parameter(PERIOD, value=value).to_parameter_msg()])
    return rig.spinner.call(client, request).results[0]


def test_health_carries_the_load_of_this_computer(sampled):
    """The real /proc of the test machine: memory from the first read, cpu from the second."""
    pad, _ = sampled.connect()
    health = sampled.state(pad, where=lambda s: 'cpu' in s['health'], timeout=4.0)['health']
    assert set(health) - {'ok', 'issues'} <= FIGURES
    assert 0.0 <= health['cpu'] <= 100.0 and 0.0 <= health['ram'] <= 100.0
    assert 0.0 <= health['ram_used'] <= health['ram_total'] and health['ram_total'] > 0.0


def test_read_only_in_a_session(sampled):
    reader = counting(sampled)
    time.sleep(1.2)  # two periods without a session
    assert reader.reads == 0 and sampled.node._load.latest is None
    pad, _ = sampled.connect()
    state = sampled.state(pad, where=lambda s: 'cpu' in s['health'], timeout=3.0)
    assert state['health'] == {
        'ok': False,
        'issues': ['no control status'],
        'cpu': 12.3,
        'ram': 56.8,
        'ram_used': 9.0,
        'ram_total': 15.3,
        'temp': 48.1,
    }
    sampled.send(pad.stop())
    assert wait_for(lambda: sampled.node._load.latest is None, 2.0), 'kept after the session'
    reads = reader.reads
    time.sleep(1.2)
    assert reader.reads == reads


def test_period_is_set_live(sampled):
    reader = counting(sampled)
    pad, _ = sampled.connect()
    sampled.state(pad, where=lambda s: 'cpu' in s['health'], timeout=3.0)
    assert set_period(sampled, 0.0).successful
    off = sampled.state(pad, where=lambda s: 'cpu' not in s['health'])
    assert FIGURES.isdisjoint(off['health'])
    reads = reader.reads
    time.sleep(1.2)
    assert reader.reads == reads, 'read while off'
    refused = set_period(sampled, 0.2)
    assert not refused.successful and PERIOD in refused.reason
    assert sampled.node.get_parameter(PERIOD).value == 0.0
    assert set_period(sampled, 0.5).successful
    sampled.state(pad, where=lambda s: 'cpu' in s['health'], timeout=3.0)
    assert reader.reads > reads


def test_temp_only_from_the_zone_types_set(ros, request, tmp_path):
    """telemetry.load_thermal_zones reaches the reader: a type no zone has leaves temp out."""
    made = bridge(request, tmp_path, Parameter(ZONES, value=['no-such-zone*']))
    try:
        assert made.node._load.reader.zone_types == ()
        pad, _ = made.connect()
        health = made.state(pad, where=lambda s: 'ram' in s['health'], timeout=4.0)['health']
        assert 'temp' not in health
    finally:
        made.close()
