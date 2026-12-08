"""Sticks: the gate, order by counter, clamp, finiteness, the single zero, the STOP hold."""

from __future__ import annotations

import math

import pytest

from dharma_bridge.core.drive import Control, Drive

LIMITS = (1.0, 0.5, 1.5)


def remote(now: float = 0.0, **changes) -> Control:
    values = {'mode': 'remote', 'remote_source': 'handheld', 'estop': False, 'armed': True}
    values.update(changes)
    return Control(received=now, **values)


@pytest.fixture
def drive() -> Drive:
    d = Drive('handheld', LIMITS)
    d.on_status(remote())
    return d


def test_forwards_one_twist_per_stick(drive):
    assert drive.on_joystick((0.5, -0.25, 1.0), 1, 0.1, live=True) == (0.5, -0.25, 1.0)
    assert drive.on_joystick((0.1, 0.0, 0.0), 2, 0.15, live=True) == (0.1, 0.0, 0.0)


@pytest.mark.parametrize(
    ('status', 'live', 'reason'),
    [
        (remote(), False, 'no session'),
        (remote(mode='auto', remote_source=''), True, 'not in remote'),
        (remote(remote_source='dashboard'), True, 'another source drives'),
        (remote(estop=True), True, 'e-stop'),
        (None, True, 'no control status'),
    ],
)
def test_gate_blocks(status, live, reason):
    drive = Drive('handheld', LIMITS)
    if status is not None:
        drive.on_status(status)
    assert drive.blocked(0.1, live) == reason
    assert drive.on_joystick((0.5, 0.0, 0.0), 1, 0.1, live=live) is None


@pytest.mark.parametrize('state', ['docking', 'charging', 'undocking', 'error'])
def test_the_robots_charge_task_blocks(drive, state):
    drive.on_charge(state)
    assert drive.blocked(0.1, True) == f"the robot's charge task runs ({state})"
    assert drive.on_joystick((0.5, 0.0, 0.0), 1, 0.1, live=True) is None
    drive.on_charge('idle')
    assert drive.blocked(0.1, True) is None
    assert drive.on_joystick((0.5, 0.0, 0.0), 2, 0.1, live=True) == (0.5, 0.0, 0.0)


def test_stale_status_blocks(drive):
    assert drive.blocked(1.4, True) is None
    assert drive.blocked(1.6, True) == 'control status stale'
    assert not drive.status_fresh(1.6)


def test_disarmed_source_still_forwards_so_the_mux_can_rearm(drive):
    drive.on_status(remote(armed=False))
    assert drive.on_joystick((0.0, 0.0, 0.0), 1, 0.1, live=True) == (0.0, 0.0, 0.0)


def test_older_counter_is_dropped(drive):
    assert drive.on_joystick((0.1, 0.0, 0.0), 5, 0.1, live=True) is not None
    assert drive.on_joystick((0.9, 0.0, 0.0), 4, 0.11, live=True) is None
    assert drive.on_joystick((0.9, 0.0, 0.0), 5, 0.11, live=True) is None


def test_clamped_to_the_limits(drive):
    assert drive.on_joystick((3.0, -2.0, 9.0), 1, 0.1, live=True) == (1.0, -0.5, 1.5)


def test_not_finite_becomes_zero(drive):
    assert drive.on_joystick((math.nan, math.inf, -math.inf), 1, 0.1, live=True) == (0, 0, 0)


def test_single_zero_after_the_sticks_stop(drive):
    drive.on_joystick((0.5, 0.0, 0.0), 1, 1.0, live=True)
    assert drive.tick(1.2) is None
    assert drive.tick(1.31) == (0.0, 0.0, 0.0)
    assert drive.tick(1.5) is None  # once


def test_no_zero_without_sticks(drive):
    assert drive.tick(5.0) is None


def test_end_gives_one_zero_and_resets_the_order(drive):
    drive.on_joystick((0.5, 0.0, 0.0), 9, 1.0, live=True)
    assert drive.end() == (0.0, 0.0, 0.0)
    assert drive.tick(2.0) is None
    drive.on_status(remote(2.0))
    assert drive.on_joystick((0.2, 0.0, 0.0), 1, 2.0, live=True) == (0.2, 0.0, 0.0)


def test_mode_change_needs_a_known_mode():
    from dharma_bridge.core.drive import mode_refusal

    assert (
        mode_refusal('fly', remote(), 'handheld', ()) == "unknown mode 'fly', use auto or remote"
    )


@pytest.mark.parametrize('target', ['auto', 'remote'])
def test_mode_change_free_in_auto_or_own_remote(target):
    from dharma_bridge.core.drive import mode_refusal

    assert mode_refusal(target, remote(mode='auto', remote_source=''), 'handheld', ()) is None
    assert mode_refusal(target, remote(), 'handheld', ()) is None


@pytest.mark.parametrize('target', ['auto', 'remote'])
def test_another_source_is_not_taken_over(target):
    from dharma_bridge.core.drive import mode_refusal

    other = remote(remote_source='dashboard')
    assert mode_refusal(target, other, 'handheld', ()) == 'dashboard drives the robot'
    assert mode_refusal(target, other, 'handheld', ('dashboard',)) is None


def test_mode_change_needs_a_control_status():
    from dharma_bridge.core.drive import mode_refusal

    assert mode_refusal('remote', None, 'handheld', ()) == 'no control status'


# the STOP hold ----------------------------------------------------------------------------

STICK = (0.5, -0.25, 1.0)


def test_held_sticks_are_published_as_zero_not_dropped(drive):
    drive.on_estop(0.1)
    assert drive.estop_pending
    assert drive.on_joystick(STICK, 1, 0.2, live=True) == (0.0, 0.0, 0.0)
    assert drive.on_joystick(STICK, 2, 0.25, live=True) == (0.0, 0.0, 0.0)
    assert drive.on_joystick(STICK, 2, 0.3, live=True) is None  # the counter rule as ever
    assert drive.tick(0.5) is None  # a zero went out 0.25 s ago: no deadman yet


def test_hold_has_no_timeout(drive):
    drive.on_estop(0.0)
    for i in range(1, 6):  # past GIVE_UP_SEC (1.0 s), the command's answer is not the hold's
        now = 0.6 * i
        drive.on_status(remote(now))
        assert drive.on_joystick(STICK, i, now, live=True) == (0.0, 0.0, 0.0)
    assert drive.estop_pending


def test_status_showing_the_estop_ends_the_hold(drive):
    drive.on_estop(0.1)
    drive.on_status(remote(0.2))  # the mux has not latched it yet
    assert drive.estop_pending
    drive.on_status(remote(0.3, estop=True))
    assert not drive.estop_pending
    assert drive.on_joystick(STICK, 1, 0.4, live=True) is None  # the latched e-stop blocks
    drive.on_status(remote(0.5))  # released at the robot: driving goes on
    assert drive.on_joystick(STICK, 2, 0.6, live=True) == STICK


@pytest.mark.parametrize('lift', ['end', 'release_estop'])
def test_session_end_and_release_end_the_hold(drive, lift):
    drive.on_estop(0.1)
    getattr(drive, lift)()
    assert not drive.estop_pending
    assert drive.on_joystick(STICK, 1, 0.2, live=True) == STICK


def test_no_hold_once_a_fresh_status_shows_the_estop(drive):
    drive.on_status(remote(0.0, estop=True))
    drive.on_estop(0.1)
    assert not drive.estop_pending  # nothing would clear it: no status change is coming


@pytest.mark.parametrize('status', [None, remote(0.0, estop=True)])
def test_hold_without_a_fresh_status(status):
    drive = Drive('handheld', LIMITS)
    if status is not None:
        drive.on_status(status)
    drive.on_estop(2.0)  # none, or an e-stop shown 2 s ago: it may be released by now
    assert drive.estop_pending
    drive.on_status(remote(2.1))
    assert drive.on_joystick(STICK, 1, 2.2, live=True) == (0.0, 0.0, 0.0)
