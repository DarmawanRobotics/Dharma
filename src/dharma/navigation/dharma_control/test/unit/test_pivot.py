"""field.pivot_min_rate: an operator's slow turn in place goes out fast enough to stay in place."""

from __future__ import annotations

from dataclasses import replace
import math

import numpy as np
import pytest

from dharma_control.core.arbiter import Arbiter
from dharma_control.core.command import ZERO, Command
from dharma_control.core.config import FieldConfig, MuxConfig
from dharma_control.core.field import FieldState
from dharma_control.core.gate import Gate
from dharma_control.core.pivot import PIVOT_DEADBAND, PIVOT_MAX_SPEED, pivot_rate
from dharma_control.core.scan import ScanData
from dharma_utils.robot import Footprint, Limits, RobotProfile
from dharma_utils.safety import KnownFreeConfig

# the Lynx S10 Pro of dharma_robots: 0.84 x 0.46 m, max_wz 1.0, yaw braking 1.6 rad/s^2
S10 = RobotProfile(
    footprint=Footprint(front=0.42, rear=0.42, half_width=0.23),
    limits=Limits(
        max_vx=1.5,
        max_vy=0.4,
        max_wz=1.0,
        max_accel=1.0,
        max_decel=0.5,
        max_yaw_accel=1.6,
        reaction_time=0.5,
    ),
)
# turning in place it wanders 0.12 m (robot.limits.turn_drift)
DRIFTING = replace(S10, limits=replace(S10.limits, turn_drift=0.12))
PIVOT = FieldConfig(pivot_min_rate=0.6)
HANDHELD = Command(0.0, 0.0, 0.27)  # the fastest pure turn the app sends
RAISED = Command(0.0, 0.0, 0.6)
N = 360
INC = 2.0 * math.pi / N
T = 10.0
PERIOD = 0.05  # 20 Hz commands


def scan(stamp: float = T, ranges=None) -> ScanData:
    r = np.full(N, 4.0) if ranges is None else np.asarray(ranges, dtype=float)
    return ScanData('base_link', stamp, -math.pi, INC, 4.0, r)


def obstacle(angle_deg: float, distance: float) -> np.ndarray:
    """Return free ranges but one point at the centre of the sector holding angle_deg."""
    ranges = np.full(N, 4.0)
    ranges[int((math.radians(angle_deg) + math.pi) // INC)] = distance
    return ranges


def gate(field: FieldConfig = PIVOT, ranges=None, mux=None, robot=S10, **kw) -> Gate:
    g = Gate(robot, mux or MuxConfig(), field, **kw)
    g.update_scan(scan(T, ranges), T)
    return g


def send(g: Gate, cmd: Command, remote: bool = True, t: float = T):
    return g.apply(cmd, remote, t, t)


def test_a_slow_turn_in_place_is_raised_keeping_its_sign():
    assert pivot_rate(HANDHELD, 0.6, 1.0) == RAISED
    assert pivot_rate(Command(0.0, 0.0, -0.27), 0.6, 1.0) == Command(0.0, 0.0, -0.6)
    edge = PIVOT_DEADBAND + 1e-3
    assert pivot_rate(Command(0.0, 0.0, edge), 0.6, 1.0) == RAISED
    still = Command(PIVOT_MAX_SPEED, -PIVOT_MAX_SPEED, 0.27)  # a stick not quite centred
    assert pivot_rate(still, 0.6, 1.0) == Command(PIVOT_MAX_SPEED, -PIVOT_MAX_SPEED, 0.6)
    assert pivot_rate(HANDHELD, 1.5, 1.0) == Command(0.0, 0.0, 1.0)  # at most max_wz


def test_motion_stick_noise_zero_faster_turns_and_off_are_not_raised():
    for cmd in (
        Command(0.1, 0.0, 0.27),  # a moving turn: the operator steers
        Command(0.0, -0.1, 0.27),
        Command(-PIVOT_MAX_SPEED - 1e-3, 0.0, 0.27),
        Command(0.0, 0.0, PIVOT_DEADBAND),  # stick noise, a stick let go
        Command(0.0, 0.0, -0.03),
        ZERO,
        Command(0.0, 0.0, 0.8),  # already faster
        Command(0.0, 0.0, -0.6),
    ):
        assert pivot_rate(cmd, 0.6, 1.0) == cmd
    assert pivot_rate(HANDHELD, 0.0, 1.0) == HANDHELD  # 0: off


def test_a_handheld_pivot_goes_out_at_the_minimum_rate_with_clear_space():
    g = gate()
    out = send(g, HANDHELD)
    assert out.command == RAISED and out.field is FieldState.CLEAR
    assert out.speed_scale == 1.0  # nothing the operator asked for was cut
    assert g.last[0] == RAISED  # the field view draws the turn the robot makes
    assert send(g, Command(0.0, 0.0, -0.27)).command == Command(0.0, 0.0, -0.6)


def test_off_by_default_and_never_in_auto():
    assert FieldConfig().pivot_min_rate == 0.0
    assert send(gate(FieldConfig()), HANDHELD).command == HANDHELD
    assert send(gate(), HANDHELD, remote=False).command == HANDHELD  # navigation, docking


def test_a_pivot_that_moves_is_untouched():
    cmd = Command(0.1, 0.0, 0.27)
    out = send(gate(), cmd)
    assert out.command == cmd and out.field is FieldState.CLEAR


def test_the_field_checks_the_raised_turn_and_can_still_slow_it():
    # a point beside the front-left corner, 26 deg of left turn away (inside the swept ring)
    g = gate(ranges=obstacle(56.5, 0.455))
    out = send(g, HANDHELD)
    expected = g.field.limit(RAISED, g.view(T, T), True)
    assert out.command == expected.command and out.field is FieldState.LIMITED
    assert HANDHELD.wz < out.command.wz < RAISED.wz  # slowed, still faster than asked
    plain = send(gate(FieldConfig(), obstacle(56.5, 0.455)), HANDHELD)
    assert plain.command == HANDHELD and plain.field is FieldState.CLEAR


def test_the_field_can_still_stop_it():
    # a point 1 cm beside the front-left corner: a left turn meets it at once
    out = send(gate(ranges=obstacle(30.5, 0.47)), HANDHELD)
    assert out.command == ZERO and out.field is FieldState.STOP
    right = send(gate(ranges=obstacle(30.5, 0.47)), Command(0.0, 0.0, -0.27))
    assert right.command == Command(0.0, 0.0, -0.6)  # turning away from it


def test_the_known_free_rule_slows_the_raised_turn_to_its_drift_rate():
    # unseen space all around, beyond the swept body but within its drift (turn_drift 0.12 m)
    kf = KnownFreeConfig(enabled=True, turn_drift_rate=0.56)
    g = gate(robot=DRIFTING, known_free=kf)
    unseen = np.full(N, S10.footprint.circumscribed_radius + 0.06)
    assert g.unseen.update('base_link', T, -math.pi, INC, unseen, 4.0) == ''
    out = send(g, HANDHELD)
    assert out.command.wz == pytest.approx(0.56) and out.field is FieldState.LIMITED
    assert send(g, HANDHELD, remote=False).command == HANDHELD  # AUTO: as it was


def test_the_health_scale_still_applies_to_the_raised_turn():
    mux = MuxConfig(use_health_limit=True, health_in_remote=True)
    g = gate(mux=mux)
    g.health.update(0.5, T)
    assert send(g, HANDHELD).command.wz == pytest.approx(0.3)
    g.health.update(0.0, T)
    assert send(g, HANDHELD).command == ZERO


def test_a_disarmed_or_held_source_gets_no_raised_turn():
    """Re-arming sees the operator's own command; the arbiter's zero is never raised."""
    mux = MuxConfig(mode='remote', remote_sources=('handheld',))
    arb, g = Arbiter(mux, T), gate(mux=mux)
    out = arb.on_command('handheld', HANDHELD, T)
    assert out == ZERO and send(g, out).command == ZERO  # disarmed: a turn is no neutral
    for _ in range(mux.rearm_neutral_count):
        assert send(g, arb.on_command('handheld', ZERO, T)).command == ZERO
    assert arb.armed
    assert send(g, arb.on_command('handheld', HANDHELD, T)).command == RAISED
    arb.engage('service')
    assert arb.on_command('handheld', HANDHELD, T) is None  # the hold timer streams zero


def test_the_release_ramp_grows_the_raised_turn_from_standstill():
    """After a stop the raised turn grows at max_yaw_accel; the ramped rates are not raised."""
    g = gate(FieldConfig(pivot_min_rate=0.6, release_ramp=True))
    t = T
    g.ramp.stopped(t)  # the mux's zero (start, mode switch, re-arm)
    rates = []
    for _ in range(12):
        t += PERIOD
        g.update_scan(scan(t), t)
        rates.append(send(g, HANDHELD, t=t).command.wz)
    step = S10.limits.max_yaw_accel * PERIOD
    assert rates[0] == pytest.approx(step)  # not 0.6 at once, not the operator's 0.27 either
    assert all(0.0 < b - a <= step + 1e-9 for a, b in zip(rates, rates[1:]) if a < 0.6)
    assert rates[-1] == pytest.approx(0.6) and not g.ramp.active
