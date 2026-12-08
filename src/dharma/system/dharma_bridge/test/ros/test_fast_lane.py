"""The fast lane on a running bridge: sticks and STOPs as they arrive, the hold, the fallback."""

from __future__ import annotations

import statistics
import sys
import time

import pytest
from rclpy.parameter import Parameter
from rig import FakeMux, Rig

from dharma_bridge import bridge_node
from dharma_bridge.core.elements import decode_json
from dharma_bridge.core.types import NEGATIVE, Cause, TypeId
from dharma_bridge.ingress import SWITCH_INTERVAL_SEC
from dharma_interfaces.msg import ControlStatus
from dharma_utils.testing import wait_for

FAST_SEC = 0.02  # the bound in a test; the aim on the robot is 5 ms
POLL_SEC = 0.0005


def unique(request) -> str:
    name = request.node.name.replace('[', '_').replace(']', '').replace('-', '_')
    return f'f{abs(hash(name)) % 10**8}'


@pytest.fixture
def slow(ros, request, tmp_path, monkeypatch):
    """A bridge whose housekeeping runs once a second: only the ingress thread is fast."""
    monkeypatch.setattr(bridge_node, 'DRAIN_PERIOD_SEC', 1.0)
    made = Rig(unique(request), tmp_path)
    yield made
    made.close()


@pytest.fixture
def threaded(ros, request, tmp_path):
    made = Rig(unique(request), tmp_path)
    yield made
    made.close()


def ready(rig, **flags):
    """Return (handheld, mux) once the bridge sees remote mode for the handheld."""
    mux = FakeMux(rig, **flags)
    mux.mode, mux.source = ControlStatus.MODE_REMOTE, 'handheld'
    mux.publish()
    pad, _ = rig.connect()
    rig.state(pad, where=lambda s: s['mode'] == 'remote' and s['remote_source'] == 'handheld')
    return pad, mux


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


def test_a_stick_is_published_as_it_arrives(slow):
    pad, _ = ready(slow)
    messages, delays = slow.remote_cmd.messages, []
    for i in range(1, 6):
        count, start = len(messages), time.monotonic()
        slow.send(pad.joystick(0.125 * i, 0.0, 0.0))
        assert wait_for(lambda n=count: len(messages) > n, 0.5, POLL_SEC), 'not published'
        delays.append(time.monotonic() - start)
        time.sleep(0.02)
    assert statistics.median(delays) <= FAST_SEC, delays  # the timer would take up to 1 s
    assert [m.linear.x for m in messages] == [0.125, 0.25, 0.375, 0.5, 0.625]


def test_a_stop_is_requested_and_answered_as_it_arrives(slow):
    pad, mux = ready(slow, on_request=False)
    start = time.monotonic()
    slow.send(pad.command(21, 'estop'))
    assert wait_for(lambda: mux.requests, 0.5, POLL_SEC), 'no e-stop request'
    requested = time.monotonic() - start
    (running,) = answers(slow, pad, 21, 1, timeout=0.5)
    answered = time.monotonic() - start
    assert running.cause == Cause.ACTIVATION_CON
    assert requested <= FAST_SEC and answered <= FAST_SEC, (requested, answered)
    zero = slow.remote_cmd.messages[0]
    assert (zero.linear.x, zero.linear.y, zero.angular.z) == (0.0, 0.0, 0.0)


def test_sticks_behind_a_stop_go_out_zero_until_released(rig):
    pad, _ = ready(rig, on_request=False, engage=False)  # the STOP never latches
    messages = rig.remote_cmd.messages
    rig.send(pad.command(22, 'estop'))
    rig.send(pad.joystick(0.75, 0.0, 0.5))  # right behind it: published, as a zero
    assert wait_for(lambda: len(messages) >= 2, 1.0)
    _, done = answers(rig, pad, 22, 2)  # running, then negative at GIVE_UP_SEC
    assert done.cause == Cause.ACTIVATION_TERM | NEGATIVE
    count = len(messages)  # the deadman's zero came long before
    rig.send(pad.joystick(0.75, 0.0, 0.5))
    assert wait_for(lambda: len(messages) > count, 1.0), 'a held stick is not dropped'
    assert all((m.linear.x, m.angular.z) == (0.0, 0.0) for m in messages), 'held'
    rig.send(pad.command(23, 'estop_release'))
    assert decode_json(rig.result(pad, 23).element)['msg'] == 'e-stop was not engaged'
    rig.send(pad.joystick(0.75, 0.0, 0.5))
    assert wait_for(lambda: messages[-1].linear.x == 0.75, 1.0), 'driving again'
    assert messages[-1].angular.z == 0.5


def test_copies_of_a_stop_give_one_request_and_an_answer_each(rig):
    pad, mux = ready(rig, on_request=False)
    for _ in range(3):  # the app's burst: one id, three datagrams
        rig.send(pad.command(24, 'estop'))
    got = answers(rig, pad, 24, 3)
    assert [a.cause for a in got] == [Cause.ACTIVATION_CON] * 3
    time.sleep(0.1)
    assert mux.requests == ['handheld'] and len(rig.remote_cmd.messages) == 1


def test_a_failed_ingress_thread_leaves_the_socket_to_the_timer(threaded):
    pad, _ = ready(threaded)
    messages = threaded.remote_cmd.messages
    threaded.send(pad.joystick(0.5, 0.0, 0.0))
    assert wait_for(lambda: messages, 1.0)

    def broken(_timeout: float):
        raise OSError('the ingress thread fails here')

    threaded.node._udp.wait = broken
    threaded.node._udp.wake()
    assert wait_for(lambda: threaded.node._ingress.failed, 2.0)
    assert wait_for(lambda: len(messages) >= 2, 1.0), 'no deadman zero'
    assert messages[1].linear.x == 0.0
    threaded.send(pad.joystick(0.25, 0.0, 0.0))
    assert wait_for(lambda: len(messages) >= 3, 1.0), 'the timer does not forward the sticks'
    assert messages[2].linear.x == 0.25
    threaded.send(pad.command(25, 'estop'))
    assert answers(threaded, pad, 25, 1)


def test_destroy_stops_the_thread_before_the_socket_closes(ros, tmp_path):
    made = Rig('fdestroy', tmp_path)
    thread = made.node._ingress._thread
    assert thread.is_alive()
    made.close()
    assert not thread.is_alive() and not made.node._ingress.failed


def test_the_thread_runs_with_a_short_switch_interval_until_destroyed(ros, tmp_path):
    before = sys.getswitchinterval()
    made = Rig('fswitch', tmp_path)
    try:
        assert sys.getswitchinterval() == pytest.approx(SWITCH_INTERVAL_SEC)
    finally:
        made.close()
    assert sys.getswitchinterval() == pytest.approx(before)


def test_without_the_thread_the_timer_reads_the_socket(ros, tmp_path):
    before = sys.getswitchinterval()
    made = Rig('ftimer', tmp_path, [Parameter('link.ingress_thread', value=False)])
    try:
        assert made.node._ingress._thread is None and not made.node._ingress.threaded
        assert sys.getswitchinterval() == pytest.approx(before), "Python's, as before the thread"
        pad, _ = ready(made)
        made.send(pad.joystick(0.5, 0.0, 0.0))
        assert wait_for(lambda: made.remote_cmd.messages, 1.0)
    finally:
        made.close()
