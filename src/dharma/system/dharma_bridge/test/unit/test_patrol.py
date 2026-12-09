"""dock_patrol: its refusals, phases, waits, ends and the calls it asks for."""

from __future__ import annotations

from dataclasses import replace

import pytest

from dharma_bridge.core.config import BridgeConfig
from dharma_bridge.core.patrol import (
    BATTERY,
    CANCEL,
    DOCK,
    ESTOP,
    NO_DOCKING,
    NO_POINT,
    NO_ROUTE,
    NOT_LOCALIZED,
    PHASES,
    REMOTE,
    RUNNING,
    START,
    STOP,
    UNDOCK,
    DockPatrol,
    Facts,
    PatrolView,
    Seen,
    on_dock,
    refusal,
    wait_reason,
)
from dharma_bridge.core.routes import NO_SITE
from dharma_bridge.core.sites import CHANGING, DOCKING, PATROL, ROUTE, busy_refusal
from dharma_bridge.core.state import Snapshot, state_json
from dharma_utils.config import ConfigError, build

OFF = Seen(docking='idle', charge='idle', nav='INACTIVE')  # off the dock, nothing running
READY = Facts(
    docking='idle', charge='idle', estop=False, remote=False, site='yard', has_point=True,
    mapping=False, localized=True, loaded=True, nav='GOAL_REACHED', holds=(), other_route='',
    changing=False,
)  # fmt: skip


def into(phase: str) -> DockPatrol:
    """Return a dock patrol from the dock (settle 1 s, wait 60 s) in phase, no call in flight."""
    p = DockPatrol(1.0, 60.0, 'yard_loop.csv', True, 0.0)
    assert p.take() == [UNDOCK]
    p.called(True, 'undocking started', 0.0)
    if phase == 'undocking':
        return p
    p.tick(OFF, 1.0)
    p.tick(OFF, 2.0)  # stood off the dock settle_sec
    if phase == 'starting':
        return p
    p.tick(OFF, 2.0)
    assert p.take() == [START]
    p.called(True, 'started', 2.0)
    p.tick(Seen(docking='idle', nav='FOLLOWING'), 3.0)
    if phase == 'patrolling':
        return p
    p.tick(Seen(docking='idle', nav='GOAL_REACHED'), 4.0)
    assert p.take() == [DOCK]
    p.called(True, 'docking started: going to the charging point (3.2 m)', 4.0)
    p.tick(Seen(docking='going', docking_message='going to the charging point: 3.0 m'), 5.0)
    if phase == 'returning':
        return p
    p.tick(Seen(docking='aligning', docking_message='aligning at the charging point'), 6.0)
    return p


def test_phases():
    assert set(RUNNING) == set(PHASES) - {'docked', 'failed', 'cancelled'}
    for phase in RUNNING:
        assert into(phase).phase == phase


def test_from_the_dock_to_the_dock():
    p = DockPatrol(6.0, 60.0, 'yard_loop.csv', True, 0.0)
    assert (p.phase, p.take(), p.answer) == ('undocking', [UNDOCK], None)
    p.tick(Seen(docking='docked', charge='charging'), 0.1)  # nothing while the call is out
    p.called(True, 'undocking started', 0.2)
    assert p.answer == (True, 'dock patrol started: leaving the dock')
    p.tick(Seen(docking='docked', charge='charging'), 0.3)  # docking/status not new yet
    p.tick(Seen(docking='undocking', docking_message='leaving the dock', charge='undocking'), 1.0)
    p.tick(OFF, 10.0)  # off the dock: the driver lets go 5 s after idle
    p.tick(OFF, 15.9)
    assert (p.phase, p.message, p.take()) == (
        'undocking', 'off the dock: waiting for the robot to settle', [])  # fmt: skip
    p.tick(OFF, 16.0)
    p.tick(OFF, 16.1)
    assert (p.phase, p.take()) == ('starting', [START])
    p.called(True, 'started', 16.2)
    assert (p.phase, p.message) == ('patrolling', 'the route runs, then docking')
    p.tick(Seen(docking='idle', nav='GOAL_REACHED'), 16.3)  # the run before, still reported
    assert (p.phase, p.take()) == ('patrolling', [])
    for nav in ('JOINING', 'FOLLOWING', 'PAUSED', 'BLOCKED', 'DWELLING', 'FOLLOWING'):
        p.tick(Seen(docking='idle', nav=nav), 20.0)
    p.tick(Seen(docking='idle', nav='GOAL_REACHED'), 900.0)  # the last lap: no timeout
    assert (p.phase, p.take()) == ('returning', [DOCK])
    p.called(True, 'docking started: going to the charging point (3.2 m)', 900.1)
    assert p.message == 'docking started: going to the charging point (3.2 m)'
    p.tick(Seen(docking='failed', docking_message='an earlier docking'), 900.2)  # not new yet
    assert p.phase == 'returning'
    p.tick(Seen(docking='going', docking_message='going to the charging point: 3.0 m'), 901.0)
    assert (p.phase, p.message) == ('returning', 'going to the charging point: 3.0 m')
    p.tick(Seen(docking='aligning', docking_message='aligning'), 910.0)
    p.tick(Seen(docking='program', docking_message="the robot's program docks"), 915.0)
    assert (p.phase, p.message) == ('docking', "the robot's program docks")
    p.tick(Seen(docking='docked', docking_message='docked: charging'), 930.0)
    assert (p.phase, p.message, p.running, p.take()) == ('docked', 'docked: charging', False, [])
    assert p.answer == (True, 'dock patrol started: leaving the dock')
    assert p.view() == PatrolView('docked', 'docked: charging', 'yard_loop.csv')


def test_off_the_dock_the_route_starts_at_once():
    p = DockPatrol(6.0, 60.0, 'yard_loop.csv', False, 0.0)
    assert (p.phase, p.take()) == ('starting', [START])
    p.called(True, 'started', 0.1)
    assert p.answer == (True, 'dock patrol started: the route runs, then docking')


def test_the_settle_starts_over_while_the_robot_is_not_off_the_dock():
    p = into('undocking')  # settle 1 s
    p.tick(OFF, 1.0)
    p.tick(Seen(docking='idle', charge='undocking'), 1.25)
    p.tick(Seen(docking='undocking', charge='idle'), 1.375)
    p.tick(OFF, 1.5)
    p.tick(OFF, 2.25)
    assert p.phase == 'undocking'
    p.tick(OFF, 2.5)
    assert p.phase == 'starting'


@pytest.mark.parametrize(
    ('rests', 'answer', 'message'),
    [
        (True, 'undocking already', 'undocking failed: undocking already'),
        (False, 'cannot start while estop holds',
         'starting the route failed: cannot start while estop holds'),
    ],
)  # fmt: skip
def test_a_failed_first_call_fails_it_and_answers_why(rests, answer, message):
    p = DockPatrol(6.0, 60.0, 'yard_loop.csv', rests, 0.0)
    p.take()
    p.called(False, answer, 0.1)
    assert (p.phase, p.message, p.answer, p.take()) == ('failed', message, (False, message), [])


@pytest.mark.parametrize(
    ('phase', 'halt'),
    [('undocking', []), ('starting', []), ('patrolling', [STOP]), ('returning', []),
     ('docking', [])],  # docking_node fails on the e-stop itself
)  # fmt: skip
def test_an_estop_ends_it_halts_the_step_and_nothing_follows(phase, halt):
    p = into(phase)
    p.tick(Seen(docking='idle', charge='idle', nav='GOAL_REACHED', estop=True), 9.0)
    assert (p.phase, p.message, p.take()) == ('failed', 'e-stop engaged', halt)
    for seen in (OFF, Seen(docking='idle', nav='GOAL_REACHED'), Seen(docking='docked')):
        p.tick(seen, 100.0)
        assert (p.phase, p.take()) == ('failed', [])
    p.end('cancelled', 'ended by nav_stop')  # ended once
    assert (p.phase, p.take()) == ('failed', [])


def in_flight(call: str) -> DockPatrol:
    """Return a dock patrol whose call is in flight."""
    if call == DOCK:
        p = into('patrolling')
        p.tick(Seen(docking='idle', nav='GOAL_REACHED'), 9.0)
    else:
        p = DockPatrol(6.0, 60.0, 'yard_loop.csv', call == UNDOCK, 0.0)
    assert p.take() == [call]
    return p


@pytest.mark.parametrize(('call', 'undo'), [(UNDOCK, []), (START, [STOP]), (DOCK, [CANCEL])])
def test_a_call_that_succeeds_after_the_end_is_undone(call, undo):
    p = in_flight(call)
    p.end('failed', 'e-stop engaged')  # the robot's own leaving is never interrupted
    assert (p.phase, p.take()) == ('failed', [])
    p.called(True, 'ok', 10.0)
    assert (p.phase, p.take()) == ('failed', undo)
    failed = in_flight(call)
    failed.end('cancelled', 'ended by nav_stop', own=STOP)
    failed.called(False, 'refused', 10.0)
    assert (failed.phase, failed.take()) == ('cancelled', [])


def test_an_end_before_the_first_answer_answers_it():
    p = in_flight(UNDOCK)
    p.end('failed', 'e-stop engaged')
    assert p.answer == (False, 'e-stop engaged')
    p.called(True, 'undocking started', 1.0)
    assert p.answer == (False, 'e-stop engaged')


@pytest.mark.parametrize(
    ('phase', 'own', 'halt'),
    [('patrolling', STOP, []), ('patrolling', CANCEL, [STOP]), ('returning', STOP, [CANCEL]),
     ('docking', CANCEL, []), ('undocking', STOP, []), ('starting', CANCEL, [])],
)  # fmt: skip
def test_nav_stop_and_dock_cancel_end_it_and_halt_the_other_step(phase, own, halt):
    p = into(phase)
    p.end('cancelled', 'ended by nav_stop', own=own)
    assert (p.phase, p.message, p.take()) == ('cancelled', 'ended by nav_stop', halt)


@pytest.mark.parametrize(
    ('nav', 'phase', 'message'),
    [
        ('OFF_PATH', 'failed', 'the route ended OFF_PATH: 2.1 m off the route'),
        ('FAILED', 'failed', 'the route ended FAILED: 2.1 m off the route'),
        ('INACTIVE', 'cancelled', 'the route was stopped: 2.1 m off the route'),
    ],
)
def test_a_route_that_ends_otherwise_does_not_dock(nav, phase, message):
    p = into('patrolling')
    p.tick(Seen(docking='idle', nav=nav, nav_message='2.1 m off the route'), 10.0)
    assert (p.phase, p.message, p.take()) == (phase, message, [])


@pytest.mark.parametrize(
    ('word', 'phase'), [('failed', 'failed'), ('idle', 'cancelled'), ('undocking', 'cancelled')]
)
def test_a_docking_that_ends_otherwise(word, phase):
    p = into('returning')
    p.tick(Seen(docking=word, docking_message='navigation was stopped'), 10.0)
    assert (p.phase, p.message) == (phase, 'docking ended: navigation was stopped')


def test_a_docking_started_meanwhile_is_followed_to_its_end():
    p = into('patrolling')  # dock_start of the app: docking's legs replace the route
    p.tick(Seen(docking='going', docking_message='going: 5.0 m', nav='FOLLOWING'), 10.0)
    assert (p.phase, p.message, p.take()) == ('returning', 'going: 5.0 m', [])
    p.tick(Seen(docking='idle', nav='GOAL_REACHED'), 11.0)  # no second docking
    assert (p.phase, p.message, p.take()) == ('cancelled', 'docking ended: idle', [])
    p = into('starting')
    p.tick(Seen(docking='program', docking_message='the robot docks'), 3.0)
    p.tick(Seen(docking='docked', docking_message='docked'), 9.0)
    assert (p.phase, p.take()) == ('docked', [])


def test_the_route_waits_to_start_then_gives_up():
    p = into('starting')  # since 2.0
    p.tick(replace(OFF, wait='REMOTE mode'), 30.0)
    assert (p.phase, p.message, p.take()) == (
        'starting', 'waiting to start the route: REMOTE mode', [])  # fmt: skip
    p.tick(replace(OFF, wait='not localized'), 62.5)
    assert (p.phase, p.message, p.take()) == (
        'failed', 'the route cannot start: not localized', [])  # fmt: skip


def test_waits_without_an_end_of_their_own_fail_after_wait_sec():
    p = into('undocking')  # docking_node times its own undocking: no end here
    for at in (30.0, 120.0, 300.0):
        p.tick(Seen(docking='undocking', charge='undocking'), at)
    assert p.phase == 'undocking'
    p.tick(Seen(docking='docked', charge='charging'), 359.5)
    assert (p.phase, p.message) == ('undocking', 'leaving the dock')
    p.tick(Seen(docking='docked', charge='charging'), 360.5)
    stuck = 'the robot did not leave the dock: docking docked, charge_state charging'
    assert (p.phase, p.message) == ('failed', stuck)
    p = DockPatrol(6.0, 60.0, 'yard_loop.csv', False, 0.0)
    p.take()
    p.called(True, 'starting: waiting for the start hooks', 0.0)
    p.tick(Seen(docking='idle', nav='INACTIVE', nav_message='start hooks failed'), 61.0)
    assert (p.phase, p.message) == ('failed', 'the route did not start: start hooks failed')
    p = into('returning')  # going since 5.0
    p.tick(Seen(), 65.1)  # docking/status stale
    assert (p.phase, p.message) == ('failed', 'docking did not go on: no docking status')
    p = in_flight(DOCK)
    p.called(True, 'docking started', 9.0)
    p.tick(Seen(docking='failed', docking_message='an earlier docking'), 69.1)
    assert (p.phase, p.message) == ('failed', 'docking did not go on: an earlier docking')


def test_refusals_in_order():
    facts = Facts(
        docking='', charge='docking', estop=True, remote=True, site='', has_point=False,
        mapping=True, localized=False, loaded=False, nav='FOLLOWING', holds=('battery', 'remote'),
        other_route='the loaded route is not of yard: load one of its routes first',
        changing=True,
    )  # fmt: skip
    steps = [
        ({'docking': 'going'}, NO_DOCKING),
        ({'estop': False}, ESTOP),
        ({'remote': False}, REMOTE),
        ({'site': 'yard'}, NO_SITE),
        ({'has_point': True}, NO_POINT),
        ({'mapping': False}, 'mapping yard: stop mapping first'),
        ({'localized': True}, NOT_LOCALIZED),
        ({'docking': 'idle'}, DOCKING),
        ({'charge': 'idle'}, "the robot's charge task runs (docking)"),
        ({'loaded': True}, NO_ROUTE),
        ({'nav': 'GOAL_REACHED'}, ROUTE),
        ({'holds': ('estop', 'operator')}, BATTERY),  # nav_resume, then a start clear them
        ({'other_route': ''}, facts.other_route),
        ({'changing': False}, CHANGING),
    ]
    for change, expected in steps:  # clear the rules one by one, in order
        assert refusal(facts) == expected
        facts = replace(facts, **change)
    assert refusal(facts) is None
    assert facts == replace(READY, holds=('estop', 'operator'))


@pytest.mark.parametrize(
    ('docking', 'charge', 'rests', 'refused'),
    [
        ('idle', 'idle', False, None),
        ('idle', '', False, None),
        ('failed', 'idle', False, None),
        ('docked', 'charging', True, None),
        ('idle', 'charging', True, None),  # on the dock, docking_node knows nothing of it
        ('docked', 'error', True, None),  # on the dock without current
        ('docked', '', True, None),  # no charge_state
        ('idle', 'error', False, "the robot's charge task runs (error)"),
        ('idle', 'docking', False, "the robot's charge task runs (docking)"),
        ('undocking', 'undocking', False, DOCKING),
        ('program', 'docking', False, DOCKING),
    ],
)
def test_on_the_dock_or_off_it(docking, charge, rests, refused):
    assert on_dock(docking, charge) == rests
    assert refusal(replace(READY, docking=docking, charge=charge)) == refused


def test_why_the_route_waits():
    assert wait_reason('control status stale', True, False, 'docking') == 'control status stale'
    assert wait_reason('', True, False, 'docking') == 'REMOTE mode'
    assert wait_reason('', False, False, 'docking') == 'not localized'
    assert wait_reason('', False, True, 'docking') == "the robot's charge task runs (docking)"
    assert wait_reason('', False, True, 'idle') == ''


def test_a_site_change_waits_for_a_dock_patrol():
    assert busy_refusal('INACTIVE', False, 'idle', '', 'idle', None, False, False, True) == PATROL
    everything = ('FOLLOWING', True, 'going', 'dock', 'docking', 'mall_b', True, True, True)
    assert busy_refusal(*everything) == PATROL


def test_state_has_dock_patrol_once_one_ran():
    assert 'dock_patrol' not in state_json(Snapshot(seq=1, source='handheld'))
    view = PatrolView('patrolling', 'the route runs, then docking', 'yard_loop.csv')
    state = state_json(Snapshot(seq=2, source='handheld', patrol=view))
    assert state['dock_patrol'] == {
        'phase': 'patrolling', 'message': 'the route runs, then docking',
        'route': 'yard_loop.csv'}  # fmt: skip


def test_dock_patrol_parameters():
    docking = build(BridgeConfig).docking
    assert (docking.patrol_settle_sec, docking.patrol_wait_sec) == (6.0, 60.0)
    with pytest.raises(ConfigError):
        build(BridgeConfig, {'docking.patrol_wait_sec': 0.5})
