"""Named commands: parsing, answers in the vectors' bytes, and the ledger by id."""

from __future__ import annotations

import pytest

from dharma_bridge.core.commands import (
    Command,
    Ledger,
    confirmation,
    parse_command,
    remote_avoidance_refusal,
    robot_command_refusal,
    termination,
)
from dharma_bridge.core.elements import encode_json


def vector_asdu(vectors, name: str) -> str:
    return next(e['asdu'] for e in vectors['from_robot'] if e['name'] == name)


def test_parse():
    element = encode_json({'id': 41, 'name': 'set_mode', 'args': {'mode': 'remote'}})
    assert parse_command(element) == Command(41, 'set_mode', {'mode': 'remote'})


def test_args_default_to_empty():
    assert parse_command(encode_json({'id': 1, 'name': 'estop'})).args == {}
    assert parse_command(encode_json({'id': 1, 'name': 'estop', 'args': None})).args == {}


@pytest.mark.parametrize(
    'body',
    [
        {'name': 'estop'},
        {'id': '1', 'name': 'estop'},
        {'id': 1.0, 'name': 'estop'},
        {'id': True, 'name': 'estop'},
        {'id': 1},
        {'id': 1, 'name': 5},
        {'id': 1, 'name': 'estop', 'args': [1]},
    ],
)
def test_parse_refuses(body):
    assert parse_command(encode_json(body)) is None


def test_parse_refuses_bad_json():
    assert parse_command(b'{"id": 1, "name": ') is None


def test_answers_are_the_vectors_bytes(vectors):
    assert confirmation(41).encode().hex() == vector_asdu(vectors, 'C_NC_NA_1 actcon')
    done = termination(41, True, '', {'mode': 'remote'})
    assert done.encode().hex() == vector_asdu(vectors, 'C_NC_NA_1 actterm')
    failed = termination(42, False, 'unknown command')
    assert failed.encode().hex() == vector_asdu(vectors, 'C_NC_NA_1 actterm negative')


def test_ledger_new_running_finished():
    ledger = Ledger()
    assert ledger.answer(7) is None
    ledger.begin(7)
    assert ledger.answer(7) == confirmation(7)  # a repeat of a running id: running again
    done = ledger.finish(7, True, 'ok')
    assert done == termination(7, True, 'ok')
    assert ledger.answer(7) == done


def test_ledger_keeps_200_answers():
    ledger = Ledger(size=200)
    for cid in range(201):
        ledger.finish(cid, True, '')
    assert ledger.answer(0) is None
    assert ledger.answer(1) is not None and ledger.answer(200) is not None
    assert len(ledger) == 200


def test_finish_without_begin():
    ledger = Ledger()
    assert ledger.finish(3, False, 'refused').negative


def test_speed_refusal():
    from dharma_bridge.core.commands import speed_refusal
    from dharma_bridge.core.state import Speed

    speed = Speed(0.4, 0.15, 1.0)
    assert speed_refusal(0.6, speed) is None
    assert speed_refusal(0.15, speed) is None and speed_refusal(1.0, speed) is None
    assert speed_refusal(1.01, speed) == 'speed must be within 0.15..1.0 m/s'
    assert speed_refusal(0.1, speed) == 'speed must be within 0.15..1.0 m/s'
    assert speed_refusal('fast', speed) == 'speed must be a number'
    assert speed_refusal(True, speed) == 'speed must be a number'
    assert speed_refusal(float('nan'), speed) == 'speed must be a number'
    assert speed_refusal(0.5, None) == 'navigation is not running'


@pytest.mark.parametrize(
    ('name', 'refusal'),
    [
        (None, 'robot_command needs args.name'),
        ('', 'robot_command needs args.name'),
        (3, 'robot_command needs args.name'),
        ('jump', 'not a robot command: jump'),
        ('control/estop/release', 'not a robot command: control/estop/release'),
        ('stand_up', None),
    ],
)
def test_robot_command_refusal(name, refusal):
    assert robot_command_refusal(name, ('stand_up', 'sit_down')) == refusal


@pytest.mark.parametrize(
    ('on', 'refusal'),
    [
        (True, None),
        (False, None),
        (None, 'remote_avoidance needs args.on (true or false)'),
        ('false', 'remote_avoidance needs args.on (true or false)'),
        (0, 'remote_avoidance needs args.on (true or false)'),
        (1.0, 'remote_avoidance needs args.on (true or false)'),
    ],
)
def test_remote_avoidance_refusal(on, refusal):
    assert remote_avoidance_refusal(on) == refusal
