"""Charging point: the robot's own program (PROGRAM, DOCKED, UNDOCKING) and taking it over."""

from __future__ import annotations

import math

from point_rig import BASE, S10, PointRig, charging_point
import pytest

from dharma_navigation.core.docking.state import D
from dharma_utils.math import Pose2D

START = Pose2D(3.9, 1.0, math.pi / 2.0)  # at the charging point already


def docked_rig(config=S10) -> PointRig:
    rig = PointRig(START, config=config)
    assert rig.dock()[0]
    decision = rig.until_state(D.DOCKED, D.FAILED)
    assert decision.report.state is D.DOCKED, decision.report.message
    return rig


def silent(rig: PointRig, since: int = 0) -> bool:
    """Return True when docking sent no command after decision index since."""
    return all(d.command is None for d in rig.decisions[since:])


def test_the_program_is_left_alone_until_charging():
    """P3: hooks, then nothing sent while the robot docks itself; docked on charging."""
    rig = PointRig(START)
    rig.dock()
    rig.until_state(D.PROGRAM)
    start = len(rig.decisions)
    rig.until_state(D.DOCKED, D.FAILED)
    assert silent(rig, start - 1)
    messages = [d.report.message for d in rig.decisions[start:]]
    assert 'the robot docks (its own program)' in messages
    assert rig.decisions[-1].report.message == 'docked: charging'


def test_the_program_that_never_starts_fails():
    rig = PointRig(START)
    rig.programs['start_charge'] = []
    rig.dock()
    decision = rig.until_state(D.FAILED, seconds=60.0)
    assert decision.report.message == (
        'the robot did not start its charging program (charge_state idle)')  # fmt: skip
    elapsed = sum(1 for d in rig.decisions if d.report.state is D.PROGRAM) * 0.05
    assert elapsed == pytest.approx(rig.config.charging_point.program_start_sec, abs=0.2)


def test_the_program_that_ends_without_charging_fails():
    rig = PointRig(START)
    rig.programs['start_charge'] = [(1.0, 'docking'), (2.0, 'idle')]
    rig.dock()
    decision = rig.until_state(D.FAILED, D.DOCKED)
    assert decision.report.message == 'the charging program ended without charging'


def test_an_error_fails_after_error_timeout_but_charging_in_time_docks():
    config = charging_point(S10, error_timeout_sec=5.0)
    rig = PointRig(START, config=config)
    rig.programs['start_charge'] = [(1.0, 'error'), (3.0, 'charging')]
    rig.dock()
    assert rig.until_state(D.DOCKED, D.FAILED).report.state is D.DOCKED
    assert any(d.report.message.endswith('charging error: waiting') for d in rig.decisions)
    rig = PointRig(START, config=config)
    rig.programs['start_charge'] = [(1.0, 'error')]
    rig.dock()
    decision = rig.until_state(D.FAILED, D.DOCKED)
    assert decision.report.message == 'the robot reports a charging error'


def test_without_a_word_the_battery_or_the_timeout_decides():
    rig = PointRig(START, config=charging_point(S10, program_timeout_sec=10.0))
    rig.reports_word = False
    rig.dock()
    decision = rig.until_state(D.FAILED, D.DOCKED, seconds=30.0)
    assert decision.report.message == 'no charging reported within 10 s (charge_state unknown)'
    rig = PointRig(START)
    rig.reports_word, rig.battery = False, False
    rig.dock()
    rig.run(4.0)
    rig.battery = True
    assert rig.until_state(D.DOCKED, D.FAILED).report.message == 'docked: charging'


def test_program_timeout_zero_is_docked_when_the_hooks_answer():
    rig = docked_rig(charging_point(S10, program_timeout_sec=0.0))
    message = 'docked (charging not confirmed: program_timeout_sec 0)'
    assert rig.decisions[-1].report.message == message


def test_program_timeout_zero_sets_no_limit_for_a_program_taken_over():
    rig = PointRig(START, config=charging_point(S10, program_timeout_sec=0.0))
    rig.program.word = 'docking'  # started outside docking (or before a restart)
    decision = rig.run(5.0)
    assert decision.report.state is D.PROGRAM, decision.report.message
    rig.program.word = 'charging'
    assert rig.run(0.2).report.state is D.DOCKED


def test_charge_state_decides_over_the_battery():
    """A battery that reports charging or full (contacts, a cable) does not dock the robot."""
    rig = PointRig(START)
    rig.battery = True  # is_charging: CHARGING or FULL
    assert not rig.tick().report.charging  # charge_state idle
    rig.dock()
    rig.until_state(D.PROGRAM)
    decision = rig.run(3.0)  # docking from +1 s, charging from +4 s
    assert decision.report.state is D.PROGRAM and not decision.report.charging
    decision = rig.until_state(D.DOCKED, D.FAILED)
    assert decision.report.state is D.DOCKED and decision.report.charging
    rig.program.run(rig.now, [(0.0, 'error')])
    decision = rig.run(0.5)
    assert decision.report.state is D.DOCKED and not decision.report.charging


def test_failing_hooks_fail_with_their_message_and_a_late_start_is_followed():
    rig = PointRig(START)
    rig.hook_answers['start_charge'] = (False, 'robot/dock: not sent: busy')
    rig.dock()
    decision = rig.until_state(D.FAILED, D.DOCKED)
    message = 'starting the charging program failed: robot/dock: not sent: busy'
    assert decision.report.message == message  # charge_state idle: the robot did not start
    rig.program.run(rig.now, [(0.5, 'docking'), (1.0, 'charging')])  # it starts after all
    assert rig.until_state(D.DOCKED, seconds=5.0).report.state is D.DOCKED


def test_a_failed_start_answer_is_followed_when_the_robot_started_anyway():
    """The driver's answer timed out ("the robot may have started"), charge_state shows it."""
    rig = PointRig(START)
    rig.hook_answers['start_charge'] = (False, 'robot/dock: timeout (the robot may have started)')
    rig.dock()
    assert rig.until_state(D.PROGRAM).hooks is not None  # answered within this tick
    rig.program.run(rig.now, [(0.0, 'docking'), (3.0, 'charging')])  # yet the robot started
    start = len(rig.decisions)
    decision = rig.run(2.0)
    assert decision.report.state is D.PROGRAM, decision.report.message
    assert decision.report.message == 'the robot docks (its own program)'
    notes = [n for d in rig.decisions for n in d.notes]
    assert any(n.startswith('start_charge failed (robot/dock: timeout') for n in notes)
    assert rig.until_state(D.DOCKED, D.FAILED).report.message == 'docked: charging'
    assert silent(rig, start)


def test_docked_says_what_the_robot_reports_and_stays_docked():
    rig = docked_rig()
    for word, message in (
        ('error', 'docked: the robot reports error (on the dock without current?)'),
        ('idle', 'docked: the robot reports idle'),
        ('charging', 'docked: charging'),
    ):
        rig.program.run(rig.now, [(0.0, word)])
        rig.run(0.5)
        assert rig.decisions[-1].report.state is D.DOCKED
        assert rig.decisions[-1].report.message == message
    assert rig.docking.cancel() == (False, 'docked: dock_stop leaves the dock')


def test_undock_waits_for_the_robots_program_and_never_moves():
    """P4: stop_charge hooks, then nothing sent until the robot reports idle."""
    rig = docked_rig()
    start = len(rig.decisions)
    assert rig.undock() == (True, 'undocking started')
    assert rig.undock() == (False, 'undocking already')
    rig.run(1.0)
    assert rig.docking.cancel() == (False, 'the robot leaves the dock: wait for it')
    decision = rig.until_state(D.IDLE, D.FAILED)
    assert decision.report.message == 'undocked' and rig.hooks == ['start_charge', 'stop_charge']
    assert silent(rig, start)
    assert any('leaves the dock (charge_state undocking)' in d.report.message
               for d in rig.decisions[start:])  # fmt: skip


def test_undock_without_a_report_of_leaving_fails():
    rig = docked_rig(charging_point(S10, undock_timeout_sec=5.0))
    rig.programs['stop_charge'] = [(0.5, 'undocking')]
    rig.undock()
    message = 'the robot did not report leaving the dock within 5 s (charge_state undocking)'
    assert rig.until_state(D.IDLE, D.FAILED).report.message == message


def test_undock_distance_backs_away_then_one_zero():
    rig = docked_rig(charging_point(S10, undock_distance=0.5))
    rig.undock()
    decision = rig.until_state(D.IDLE, D.FAILED)
    assert decision.report.message == 'undocked'
    moves = [c for state, c in rig.commands if state is D.UNDOCKING]
    assert moves and all(c.vx < 0.0 and c.vy == c.wz == 0.0 for c in moves)
    assert decision.command is not None and decision.command.vx == 0.0  # the zero at the end
    assert Pose2D(3.9, 1.0).distance(rig.pose) == pytest.approx(0.5, abs=0.05)


def test_cancel_while_backing_away_sends_one_zero():
    rig = docked_rig(charging_point(S10, undock_distance=1.0))
    rig.undock()
    rig.run(10.0, lambda d: d.command is not None and d.command.vx < 0.0)
    assert rig.docking.cancel('cancelled by docking/cancel')[0]
    decision = rig.tick()
    assert decision.report.state is D.IDLE and decision.command.vx == 0.0


def test_undock_from_idle_stops_the_charge():
    rig = PointRig(START)
    assert rig.undock()[0]
    assert rig.until_state(D.IDLE, D.FAILED).report.message == 'undocked'
    assert rig.hooks == ['stop_charge']


@pytest.mark.parametrize('phase', [D.PROGRAM, D.DOCKED])
def test_dock_stop_is_not_refused_on_the_estop(phase):
    """Dharma's e-stop does not stop the robot's own program; stop_charge does: never refused."""
    rig = PointRig(START)
    rig.dock()
    rig.until_state(phase)
    rig.run(1.5 if phase is D.PROGRAM else 0.5)  # the program reports docking / charging
    assert rig.docking.state is phase
    rig.estop = True
    rig.run(0.5)
    assert not rig.docking.cancel()[0]  # "dock_stop stops it"
    start = len(rig.decisions)
    assert rig.undock() == (True, 'undocking started')
    decision = rig.until_state(D.IDLE, D.FAILED)
    assert decision.report.message == 'undocked' and rig.hooks[-1] == 'stop_charge'
    assert silent(rig, start)


def test_the_back_off_does_not_move_on_the_estop():
    """undock_distance: the robot's program left the dock, then Dharma's own move fails."""
    rig = docked_rig(charging_point(S10, undock_distance=0.5))
    rig.estop = True
    start = len(rig.commands)
    assert rig.undock()[0]
    decision = rig.until_state(D.IDLE, D.FAILED)
    assert decision.report.message == 'e-stop engaged' and rig.hooks[-1] == 'stop_charge'
    assert all(c.vx == c.vy == c.wz == 0.0 for _, c in rig.commands[start:])


def test_without_stop_hooks_and_charge_state_undock_is_done_at_once():
    """M20: nothing ends a charge and nothing reports leaving: no wait for the battery."""
    rig = PointRig(START, config=BASE)
    rig.reports_word = False
    rig.dock()
    assert rig.until_state(D.DOCKED, D.FAILED).report.message == 'at the charging point'
    rig.battery = True  # it charges at the point
    assert rig.undock() == (True, 'undocked')
    assert rig.tick().report.state is D.IDLE and rig.hooks == [] and rig.commands == []
    rig = PointRig(START, config=charging_point(BASE, undock_distance=0.3))
    rig.reports_word = False
    assert rig.undock() == (True, 'undocking started')  # backs away undock_distance
    assert rig.until_state(D.IDLE, D.FAILED).report.message == 'undocked'


def test_a_failed_stop_answer_is_followed_while_the_robot_leaves():
    """The driver's answer failed, yet charge_state shows the robot leaving: UNDOCKING ends."""
    rig = docked_rig()
    rig.hook_answers['stop_charge'] = (False, 'robot/undock: timeout')
    assert rig.undock()[0]
    rig.program.run(rig.now, [(0.0, 'undocking'), (3.0, 'idle')])
    decision = rig.until_state(D.IDLE, D.FAILED, seconds=10.0)
    assert decision.report.state is D.IDLE and decision.report.message == 'undocked'


def test_a_failed_stop_answer_while_charging_fails_and_a_late_exit_is_followed():
    rig = docked_rig()
    rig.hook_answers['stop_charge'] = (False, 'robot/undock: not sent')
    rig.undock()
    decision = rig.until_state(D.IDLE, D.FAILED, seconds=5.0)
    assert decision.report.message == 'stopping the charge failed: robot/undock: not sent'
    rig.program.run(rig.now, [(0.5, 'undocking'), (1.5, 'idle')])  # its own remote, say
    assert rig.until_state(D.IDLE, seconds=5.0).report.message == 'undocked'


@pytest.mark.parametrize(
    ('word', 'state', 'message'),
    [
        ('docking', D.PROGRAM, "the robot's charging program runs (started outside docking)"),
        ('charging', D.DOCKED, 'docked: charging'),
        ('undocking', D.UNDOCKING, "the robot's program leaves the dock (charge_state undocking)"),
        ('error', D.FAILED, 'the robot reports a charging error'),
    ],
)
def test_the_robots_own_program_is_taken_over(word, state, message):
    """P5: a word heard first or changed (a docking_node restart, a raw dock) is followed."""
    rig = PointRig(START)
    rig.program.word = word
    decision = rig.tick()
    assert decision.report.state is state and decision.report.message == message
    assert decision.changed and rig.calls == [] and rig.hooks == []


def test_a_cable_is_no_program_to_take_over():
    """line_charging: IDLE stays IDLE; plugged in while going, docking fails with the reason."""
    rig = PointRig(START)
    rig.program.word = 'line_charging'
    decision = rig.run(0.5)
    assert decision.report.state is D.IDLE and rig.calls == [] and rig.hooks == []
    assert decision.report.charge_state == 'line_charging' and not decision.report.charging
    rig = PointRig(Pose2D(0.0, 0.0, 0.0))
    rig.dock()
    rig.run(1.0)
    rig.program.word = 'line_charging'
    decision = rig.until_state(D.FAILED, seconds=0.2)
    assert decision.report.message == (
        'the robot charges by cable (charge_state line_charging): unplug it first')  # fmt: skip
    assert rig.calls[-1] == 'stop'


def test_a_standing_word_is_not_taken_over_again():
    rig = PointRig(START)
    rig.program.word = 'error'
    assert rig.tick().report.state is D.FAILED
    assert rig.docking.cancel() == (True, 'cancelled')
    assert rig.run(1.0).report.state is D.IDLE  # still error: not taken over again
    rig.program.word = 'docking'
    assert rig.run(0.2).report.state is D.PROGRAM


def test_no_take_over_while_the_tag_docking_runs():
    rig = PointRig(START)
    rig.adopt, rig.program.word = False, 'charging'
    assert rig.run(0.5).report.state is D.IDLE


def test_a_word_while_going_stops_navigation_and_follows_the_robot():
    rig = PointRig(Pose2D(0.0, 0.0, 0.0))
    rig.dock()
    rig.run(1.0)
    rig.program.word = 'docking'
    decision = rig.until_state(D.PROGRAM, seconds=0.2)
    assert decision.report.state is D.PROGRAM and rig.calls[-1] == 'stop'


def test_an_internal_error_fails_and_the_word_is_taken_again():
    rig = docked_rig()
    rig.docking.internal_error('boom')
    assert rig.docking.state is D.FAILED and rig.docking.message == 'internal error: boom'
    decision = rig.tick()  # still charging: followed again
    assert decision.report.state is D.DOCKED and decision.report.message == 'docked: charging'
    assert 'FAILED: internal error: boom' in decision.notes
