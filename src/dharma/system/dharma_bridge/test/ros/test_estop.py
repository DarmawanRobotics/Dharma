"""estop from the handheld: zero, the request topic, the engage service, the answer."""

from __future__ import annotations

import time

from rig import FakeMux

from dharma_bridge.core.elements import decode_json
from dharma_bridge.core.types import NEGATIVE, Cause, TypeId
from dharma_utils.testing import wait_for


def answers(rig, pad, cid: int, count: int, timeout: float = 3.0) -> list:
    """Return the first count answers to command cid."""
    got = []

    def collect(datagrams) -> bool:
        while datagrams:
            asdu = pad.open(datagrams.pop(0))
            if asdu is None or asdu == 'stop' or asdu.type != TypeId.C_NC_NA_1:
                continue
            if decode_json(asdu.element).get('id') == cid:
                got.append(asdu)
        return len(got) >= count

    rig.receive(timeout, until=collect)
    return got


def test_offered_in_the_welcome(rig):
    _, welcome = rig.connect()
    assert 'estop' in welcome['commands']


def test_request_topic_then_positive_answer(rig):
    mux = FakeMux(rig)
    pad, _ = rig.connect()
    rig.send(pad.command(11, 'estop'))
    running, done = answers(rig, pad, 11, 2)
    assert running.cause == Cause.ACTIVATION_CON
    assert done.cause == Cause.ACTIVATION_TERM and decode_json(done.element)['id'] == 11
    assert mux.requests == ['handheld'] and mux.engage_calls == 0
    assert wait_for(lambda: rig.remote_cmd.messages, 1.0), 'no zero command'
    zero = rig.remote_cmd.messages[0]
    assert (zero.linear.x, zero.linear.y, zero.angular.z) == (0.0, 0.0, 0.0)


def test_engage_service_when_the_topic_is_not_confirmed(rig):
    mux = FakeMux(rig, on_request=False)
    pad, _ = rig.connect()
    start = time.monotonic()
    rig.send(pad.command(12, 'estop'))
    _, done = answers(rig, pad, 12, 2)
    assert not done.negative and mux.engage_calls == 1
    assert time.monotonic() - start >= 0.2


def test_negative_when_nothing_confirms(rig):
    mux = FakeMux(rig, on_request=False, engage=False)
    pad, _ = rig.connect()
    start = time.monotonic()
    rig.send(pad.command(13, 'estop'))
    _, done = answers(rig, pad, 13, 2)
    assert done.cause == Cause.ACTIVATION_TERM | NEGATIVE
    assert decode_json(done.element)['msg'] == 'e-stop not confirmed by control/status'
    assert time.monotonic() - start >= 1.0 and mux.engage_calls == 1


def test_negative_without_any_mux(rig):
    pad, _ = rig.connect()
    rig.send(pad.command(14, 'estop'))
    _, done = answers(rig, pad, 14, 2)
    assert done.negative


def test_repeat_while_running_and_after(rig):
    FakeMux(rig, on_request=False)
    pad, _ = rig.connect()
    rig.send(pad.command(15, 'estop'))
    (first,) = answers(rig, pad, 15, 1)
    rig.send(pad.command(15, 'estop'))
    second, done = answers(rig, pad, 15, 2)
    assert first.cause == second.cause == Cause.ACTIVATION_CON
    rig.send(pad.command(15, 'estop'))
    (again,) = answers(rig, pad, 15, 1)
    assert again == done


def test_accepted_with_a_stale_status(rig):
    mux = FakeMux(rig)
    mux._timer.cancel()
    pad, _ = rig.connect()
    rig.state(pad, where=lambda s: 'control status stale' in s['health']['issues'], timeout=3.0)
    rig.send(pad.command(16, 'estop'))
    _, done = answers(rig, pad, 16, 2)
    assert not done.negative


def test_engage_service_after_the_session_ends(rig):
    mux = FakeMux(rig, on_request=False)
    pad, _ = rig.connect()
    rig.send(pad.command(17, 'estop'))
    answers(rig, pad, 17, 1)
    rig.send(pad.stop())
    assert wait_for(lambda: mux.engage_calls == 1, 2.0), 'no engage call after the session end'
    assert mux.requests == ['handheld']
