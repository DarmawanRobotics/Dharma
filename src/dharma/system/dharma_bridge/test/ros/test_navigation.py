"""Navigation commands and the patrol speed (speed.cruise of the follower)."""

from __future__ import annotations

import pytest
import rclpy
from rig import FakeMux, FakeNavigation

from dharma_bridge.core.elements import decode_json


@pytest.fixture
def follower(rig):
    """A stand-in path_follower_node with the speed parameters."""
    node = rclpy.create_node('path_follower_node', namespace=rig.ns)
    node.declare_parameter('speed.cruise', 0.4)
    node.declare_parameter('speed.min_speed', 0.1)
    node.declare_parameter('speed.approach_speed', 0.15)
    rig.executor.add_node(node)
    yield node
    rig.executor.remove_node(node)
    node.destroy_node()


def run(rig, pad, cid: int, name: str, args=None):
    rig.send(pad.command(cid, name, args))
    done = rig.result(pad, cid)
    return not done.negative, decode_json(done.element)['msg']


def test_offered(rig):
    _, welcome = rig.connect()
    for name in ('nav_start', 'nav_stop', 'nav_pause', 'nav_resume', 'nav_speed'):
        assert name in welcome['commands']


@pytest.mark.parametrize('name', ['start', 'stop', 'pause', 'resume'])
def test_commands_call_the_navigation_services(rig, name):
    FakeMux(rig)
    nav = FakeNavigation(rig)
    pad, _ = rig.connect()
    assert run(rig, pad, 1, f'nav_{name}') == (True, name)
    assert nav.calls == [name]


def test_without_navigation(rig):
    FakeMux(rig)
    pad, _ = rig.connect()
    assert run(rig, pad, 2, 'nav_start') == (False, 'navigation/start is not available')


def test_speed_in_the_state(rig, follower):
    FakeMux(rig)
    pad, _ = rig.connect()
    state = rig.state(pad, where=lambda s: 'speed' in s, timeout=3.0)
    assert state['speed'] == {'target': 0.4, 'min': 0.15, 'max': 1.0}


def test_nav_speed_sets_cruise(rig, follower):
    FakeMux(rig)
    pad, _ = rig.connect()
    rig.state(pad, where=lambda s: 'speed' in s, timeout=3.0)
    assert run(rig, pad, 3, 'nav_speed', {'speed': 0.6})[0]
    assert follower.get_parameter('speed.cruise').value == 0.6
    rig.state(pad, where=lambda s: s.get('speed', {}).get('target') == 0.6, timeout=3.0)


@pytest.mark.parametrize(
    ('value', 'msg'),
    [(2.0, 'speed must be within 0.15..1.0 m/s'), ('fast', 'speed must be a number')],
)
def test_nav_speed_refused(rig, follower, value, msg):
    FakeMux(rig)
    pad, _ = rig.connect()
    rig.state(pad, where=lambda s: 'speed' in s, timeout=3.0)
    assert run(rig, pad, 4, 'nav_speed', {'speed': value}) == (False, msg)
    assert follower.get_parameter('speed.cruise').value == 0.4


def test_nav_speed_without_navigation(rig):
    FakeMux(rig)
    pad, _ = rig.connect()
    assert run(rig, pad, 5, 'nav_speed', {'speed': 0.5}) == (False, 'navigation is not running')
