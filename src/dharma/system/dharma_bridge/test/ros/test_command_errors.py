"""A command that raises is answered negative and does not stop the sticks' zero."""

from __future__ import annotations

from rig import FakeMux

from dharma_bridge.core.elements import decode_json
from dharma_utils.testing import wait_for


def broken(*_args):
    raise RuntimeError('broken')


def remote(rig, pad, cid: int = 1):
    rig.send(pad.command(cid, 'set_mode', {'mode': 'remote'}))
    assert not rig.result(pad, cid).negative
    rig.state(pad, where=lambda s: s['mode'] == 'remote')


def test_a_raising_handler_is_answered_negative(rig):
    FakeMux(rig)
    pad, _ = rig.connect()
    rig.node._commands._handlers['nav_start'] = broken
    rig.send(pad.command(21, 'nav_start'))
    done = rig.result(pad, 21)
    assert done.negative and decode_json(done.element)['msg'] == 'internal error'


def test_a_raising_poll_is_answered_negative_once(rig):
    FakeMux(rig)
    pad, _ = rig.connect()
    commands = rig.node._commands

    def start(command, _now):
        commands.running(command.id, None, broken)

    commands._handlers['nav_start'] = start
    rig.send(pad.command(22, 'nav_start'))
    done = rig.result(pad, 22)
    assert done.negative and decode_json(done.element)['msg'] == 'internal error'
    assert wait_for(lambda: not commands._jobs, 1.0), 'the failed job is still polled'


def test_the_sticks_zero_survives_a_raising_command_tick(rig):
    FakeMux(rig)
    pad, _ = rig.connect()
    remote(rig, pad)
    rig.node._commands.speed.tick = broken
    rig.send(pad.joystick(0.5, 0.0, 0.0))
    assert wait_for(lambda: len(rig.remote_cmd.messages) >= 2, 2.0), 'no zero after the sticks'
    zero = rig.remote_cmd.messages[-1]
    assert (zero.linear.x, zero.linear.y, zero.angular.z) == (0.0, 0.0, 0.0)
