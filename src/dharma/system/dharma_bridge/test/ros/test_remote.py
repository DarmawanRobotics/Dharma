"""set_mode and the sticks: pause on entering, the gate, link loss and a stale status."""

from __future__ import annotations

import time

import pytest
from rclpy.parameter import Parameter
from rig import FakeMux, FakeNavigation, Rig

from dharma_bridge.core.elements import decode_json
from dharma_bridge.core.types import NEGATIVE, Cause
from dharma_interfaces.msg import ControlStatus
from dharma_utils.testing import wait_for


def remote(rig, pad, cid: int = 1) -> dict:
    rig.send(pad.command(cid, 'set_mode', {'mode': 'remote'}))
    done = rig.result(pad, cid)
    return {'ok': not done.negative, **decode_json(done.element)}


def test_offered(rig):
    _, welcome = rig.connect()
    assert 'set_mode' in welcome['commands']


def test_entering_remote_pauses_navigation_first(rig):
    mux, nav = FakeMux(rig), FakeNavigation(rig)
    pad, _ = rig.connect()
    result = remote(rig, pad)
    assert result == {'ok': True, 'id': 1, 'msg': 'mode remote', 'data': {'mode': 'remote'}}
    assert nav.calls == ['pause'] and mux.set_modes == [('remote', 'handheld')]
    assert rig.state(pad, where=lambda s: s['mode'] == 'remote')['remote_source'] == 'handheld'


def test_remote_without_navigation(rig):
    mux = FakeMux(rig)
    pad, _ = rig.connect()
    assert remote(rig, pad)['ok'] and mux.set_modes == [('remote', 'handheld')]


def test_sticks_forwarded_in_remote_with_a_single_zero_after(rig):
    FakeMux(rig)
    pad, _ = rig.connect()
    assert remote(rig, pad)['ok']
    rig.state(pad, where=lambda s: s['mode'] == 'remote')
    rig.send(pad.joystick(3.0, -0.25, 0.5))
    assert wait_for(lambda: len(rig.remote_cmd.messages) >= 1, 1.0)
    first = rig.remote_cmd.messages[0]
    assert (first.linear.x, first.linear.y, first.angular.z) == (1.0, -0.25, 0.5)
    assert wait_for(lambda: len(rig.remote_cmd.messages) >= 2, 1.0)
    zero = rig.remote_cmd.messages[1]
    assert (zero.linear.x, zero.angular.z) == (0.0, 0.0)
    time.sleep(0.5)
    assert len(rig.remote_cmd.messages) == 2, 'one zero only, no held value'


def test_sticks_dropped_in_auto(rig):
    FakeMux(rig)
    pad, _ = rig.connect()
    rig.state(pad, where=lambda s: s['mode'] == 'auto' and not s['health']['issues'])
    rig.send(pad.joystick(0.5, 0.0, 0.0))
    time.sleep(0.5)
    assert rig.remote_cmd.messages == []


def test_leaving_remote_sends_a_zero_then_auto(rig):
    mux = FakeMux(rig)
    pad, _ = rig.connect()
    assert remote(rig, pad)['ok']
    rig.send(pad.command(2, 'set_mode', {'mode': 'auto'}))
    done = rig.result(pad, 2)
    assert not done.negative and mux.set_modes[-1] == ('auto', '')
    assert rig.remote_cmd.messages, 'no zero before auto'


def test_unknown_mode(rig):
    FakeMux(rig)
    pad, _ = rig.connect()
    rig.send(pad.command(3, 'set_mode', {'mode': 'fly'}))
    done = rig.result(pad, 3)
    assert done.cause == Cause.ACTIVATION_TERM | NEGATIVE


@pytest.mark.parametrize('target', ['remote', 'auto'])
def test_another_source_is_kept(rig, target):
    mux = FakeMux(rig)
    mux.mode, mux.source = ControlStatus.MODE_REMOTE, 'dashboard'
    mux.publish()
    pad, _ = rig.connect()
    rig.state(pad, where=lambda s: s.get('remote_source') == 'dashboard')
    rig.send(pad.command(4, 'set_mode', {'mode': target}))
    done = rig.result(pad, 4)
    assert done.negative and decode_json(done.element)['msg'] == 'dashboard drives the robot'
    assert mux.set_modes == []


def test_preempt_sources_allow_taking_over(ros, tmp_path):
    rig = Rig('preempt', tmp_path, [Parameter('drive.preempt_sources', value=['dashboard'])])
    try:
        mux = FakeMux(rig)
        mux.mode, mux.source = ControlStatus.MODE_REMOTE, 'dashboard'
        mux.publish()
        pad, _ = rig.connect()
        rig.state(pad, where=lambda s: s.get('remote_source') == 'dashboard')
        assert remote(rig, pad, 5)['ok'] and mux.set_modes == [('remote', 'handheld')]
    finally:
        rig.close()


def test_link_loss_in_remote_zero_and_stay_remote(rig):
    mux = FakeMux(rig)
    pad, _ = rig.connect()
    assert remote(rig, pad)['ok']
    rig.state(pad, where=lambda s: s['mode'] == 'remote')
    before = len(rig.remote_cmd.messages)
    rig.send(pad.stop())
    assert wait_for(lambda: len(rig.remote_cmd.messages) > before, 1.0), 'no zero'
    time.sleep(0.3)
    assert mux.set_modes == [('remote', 'handheld')] and mux.requests == []
    assert mux.mode == ControlStatus.MODE_REMOTE


def test_silent_handheld_in_remote_zero_and_stay_remote(rig):
    mux = FakeMux(rig)
    pad, _ = rig.connect()
    assert remote(rig, pad)['ok']
    before = len(rig.remote_cmd.messages)
    assert wait_for(lambda: len(rig.remote_cmd.messages) > before, 4.5), 'no zero on timeout'
    assert mux.set_modes == [('remote', 'handheld')] and mux.requests == []


def test_stale_status_drops_sticks_and_refuses_commands(rig):
    mux = FakeMux(rig)
    pad, _ = rig.connect()
    assert remote(rig, pad)['ok']
    mux._timer.cancel()
    rig.state(pad, where=lambda s: 'control status stale' in s['health']['issues'], timeout=3.0)
    rig.send(pad.joystick(0.5, 0.0, 0.0))
    rig.send(pad.command(6, 'set_mode', {'mode': 'auto'}))
    done = rig.result(pad, 6)
    assert done.negative and decode_json(done.element)['msg'] == 'control status stale'
    assert all(m.linear.x == 0.0 for m in rig.remote_cmd.messages)
