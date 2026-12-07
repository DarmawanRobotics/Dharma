"""estop_release: only the bridge's own e-stop, through the mux."""

from __future__ import annotations

import pytest
from rig import FakeMux

from dharma_bridge.core.elements import decode_json


def release(rig, pad, cid: int):
    rig.send(pad.command(cid, 'estop_release'))
    done = rig.result(pad, cid)
    return not done.negative, decode_json(done.element)['msg']


def test_offered(rig):
    _, welcome = rig.connect()
    assert 'estop_release' in welcome['commands']


def test_own_estop_is_released(rig):
    mux = FakeMux(rig)
    pad, _ = rig.connect()
    rig.send(pad.command(1, 'estop'))
    rig.result(pad, 1)
    assert release(rig, pad, 2) == (True, 'e-stop released')
    assert mux.release_calls == 1 and mux.reasons == []


@pytest.mark.parametrize('other', ['service', 'rviz', 'hardware e-stop'])
def test_estop_of_others_is_kept(rig, other):
    mux = FakeMux(rig)
    mux.reasons = ['handheld', other]
    mux.publish()
    pad, _ = rig.connect()
    rig.state(pad, where=lambda s: s.get('estop_reasons') == ['handheld', other])
    ok, msg = release(rig, pad, 3)
    assert not ok and msg == f'e-stop also engaged by: {other}; release it there'
    assert mux.release_calls == 0 and mux.reasons == ['handheld', other]


def test_not_engaged_is_a_no_op(rig):
    mux = FakeMux(rig)
    pad, _ = rig.connect()
    rig.state(pad, where=lambda s: 'estop_reasons' in s)
    assert release(rig, pad, 4) == (True, 'e-stop was not engaged')
    assert mux.release_calls == 0


def test_refused_with_a_stale_status(rig):
    mux = FakeMux(rig)
    mux.reasons = ['handheld']
    mux.publish()
    mux._timer.cancel()
    pad, _ = rig.connect()
    rig.state(pad, where=lambda s: 'control status stale' in s['health']['issues'], timeout=3.0)
    ok, msg = release(rig, pad, 5)
    assert not ok and msg == 'control status stale' and mux.release_calls == 0
