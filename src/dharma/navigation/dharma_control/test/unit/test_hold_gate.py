"""field.pivot_hold in the gate: the field checks the held turn, never slower than plain."""

from __future__ import annotations

from dataclasses import replace
import math

import numpy as np
import pytest

from dharma_control.core.command import ZERO, Command
from dharma_control.core.config import FieldConfig, MuxConfig
from dharma_control.core.field import FieldState
from dharma_control.core.gate import Gate
from dharma_control.core.hold import HoldConfig, HoldState, OdomPose
from dharma_control.core.scan import ScanData
from dharma_utils.robot import Footprint, Limits, RobotProfile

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
HOLD = HoldConfig(enabled=True, feedforward=0.0)  # feedback alone: gain 1.0 per m
TURN = Command(0.0, 0.0, 0.6)
N = 360
INC = 2.0 * math.pi / N
T = 10.0
STEP = 0.05


def scan(stamp: float, ranges=None) -> ScanData:
    r = np.full(N, 4.0) if ranges is None else np.asarray(ranges, dtype=float)
    return ScanData('base_link', stamp, -math.pi, INC, 4.0, r)


def obstacle(angle_deg: float, distance: float) -> np.ndarray:
    """Return free ranges but one point at the centre of the sector holding angle_deg."""
    ranges = np.full(N, 4.0)
    ranges[int((math.radians(angle_deg) + math.pi) // INC) % N] = distance
    return ranges


class Rig:
    """A gate fed a fresh scan before every command, the body at a pose in the odom frame."""

    def __init__(self, hold=HOLD, ranges=None, mux=None, robot=S10, **field):
        self.gate = Gate(robot, mux or MuxConfig(), FieldConfig(pivot_hold=hold, **field))
        self.ranges, self.t = ranges, T

    def send(self, cmd: Command, x=0.0, y=0.0, yaw=0.0, remote=True, pose=True):
        self.t += STEP
        self.gate.update_scan(scan(self.t, self.ranges), self.t)
        at = OdomPose(x, y, yaw, self.t) if pose else None
        return self.gate.apply(cmd, remote, self.t, self.t, at)


def held(rig: Rig, cmd=TURN, dx=0.05, remote=True):
    """Start a turn at the origin, then send it with the body dx ahead; return the result."""
    rig.send(cmd, remote=remote)  # the anchor
    return rig.send(cmd, dx, remote=remote)


@pytest.mark.parametrize('remote', [True, False])
def test_a_held_turn_goes_out_where_the_field_lets_it(remote):
    rig = Rig()
    out = held(rig, remote=remote)
    assert out.command == Command(pytest.approx(-0.05), pytest.approx(0.0), 0.6)
    assert out.field is FieldState.CLEAR and out.speed_scale == 1.0  # the turn as asked
    assert rig.gate.last[0] == out.command  # the field view draws what goes out
    assert rig.gate.hold.state is HoldState.HOLD


def test_a_raised_remote_turn_is_held_at_its_raised_rate():
    rig = Rig(pivot_min_rate=0.6)
    out = held(rig, Command(0.0, 0.0, 0.27))
    assert out.command == Command(pytest.approx(-0.05), pytest.approx(0.0), 0.6)
    assert out.speed_scale == 1.0


def test_off_nothing_changes():
    """Poses or none, the hold off: every output and field state as without the feature."""
    commands = [TURN, Command(0.0, 0.0, -0.27), Command(0.3, 0.1, 0.2), ZERO, TURN, TURN]
    scans = [None, obstacle(-180.0, 0.5), obstacle(37.5, 0.47), obstacle(0.0, 0.7)]
    fields = [{}, {'pivot_min_rate': 0.6}, {'release_ramp': True}, {'steer_straight': True}]
    for ranges in scans:
        for field in fields:
            for remote in (True, False):
                plain = Rig(HoldConfig(), ranges, **field)
                posed = Rig(HoldConfig(), ranges, **field)
                stale = Rig(HOLD, ranges, **field)  # on, but never a pose
                for i, cmd in enumerate(commands):
                    a = plain.send(cmd, remote=remote, pose=False)
                    b = posed.send(cmd, 0.01 * i, -0.02 * i, 0.3 * i, remote=remote)
                    c = stale.send(cmd, remote=remote, pose=False)
                    assert a == b == c
                    assert plain.gate.last[0] == posed.gate.last[0] == stale.gate.last[0]


def test_a_stale_pose_gives_the_plain_turn():
    rig = Rig()
    rig.send(TURN)
    rig.t += 1.0  # the next pose is 1 s old
    rig.gate.update_scan(scan(rig.t), rig.t)
    old = OdomPose(0.1, 0.0, 0.0, rig.t - 0.5)
    assert rig.gate.apply(TURN, True, rig.t, rig.t, old).command == TURN
    assert rig.send(TURN, pose=False).command == TURN
    assert rig.gate.hold.state is HoldState.STALE


def test_something_behind_the_plain_turn_goes_out():
    """A point 8 cm behind: the field refuses the correction, never the turn."""
    rig = Rig(ranges=obstacle(-180.0, 0.5))
    out = held(rig)
    assert out.command == TURN and out.field is FieldState.CLEAR
    assert rig.gate.last[0] == TURN


def test_a_correction_only_slowed_by_the_field_passes_in_part():
    """A point 0.42 m behind: the correction slowed to its separation speed, the turn whole."""
    rig = Rig(ranges=obstacle(-180.0, 0.84))
    out = held(rig, dx=0.08)
    assert -0.08 < out.command.vx < -0.02 and out.command.wz == pytest.approx(0.6)
    assert out.field is FieldState.LIMITED


def test_the_hold_never_slows_a_turn_the_field_allows():
    for angle in range(-180, 180, 15):
        for distance in (0.47, 0.5, 0.6, 0.85):
            for wz in (0.6, -1.0):
                turn, ranges = Command(0.0, 0.0, wz), obstacle(angle, distance)
                with_hold, without = Rig(ranges=ranges), Rig(HoldConfig(), ranges)
                for dx, dy in ((0.0, 0.0), (0.06, 0.02), (0.1, -0.05)):
                    out = with_hold.send(turn, dx, dy).command
                    plain = without.send(turn, pose=False).command
                    assert abs(out.wz) >= abs(plain.wz) - 1e-9
                    assert out.speed <= HOLD.max_speed + 1e-12


def test_a_stale_scan_in_remote_keeps_the_plain_turns_cap():
    """remote_degraded_speed caps the fastest point: the correction would turn it slower."""
    rig = Rig()
    rig.send(TURN)
    rig.t += 1.0  # no scan for a second: STALE
    out = rig.gate.apply(TURN, True, rig.t, rig.t, OdomPose(0.05, 0.0, 0.0, rig.t))
    plain = Rig(HoldConfig())
    plain.send(TURN)
    plain.t += 1.0
    expected = plain.gate.apply(TURN, True, plain.t, plain.t)
    assert out == expected and out.field is FieldState.STALE
    assert 0.0 < out.command.wz < 0.6 and out.command.speed == 0.0


def test_the_health_scale_applies_to_the_correction():
    rig = Rig(mux=MuxConfig(use_health_limit=True))
    rig.gate.health.update(0.5, rig.t)
    out = held(rig, remote=False)
    assert out.command == Command(pytest.approx(-0.025), pytest.approx(0.0), 0.3)


def test_the_release_ramp_grows_the_plain_turn_back_first():
    rig = Rig(release_ramp=True)
    rig.gate.ramp.stopped(rig.t)  # the mux's zero: a mode switch, the watchdog
    outs = [rig.send(TURN, 0.05 if i else 0.0) for i in range(12)]  # anchored at the first
    growing = [o.command for o in outs if abs(o.command.wz) < 0.6 - 1e-9]
    assert growing and all(c.speed == 0.0 for c in growing)  # no correction while it grows
    assert outs[-1].command.vx == pytest.approx(-0.05)  # then held


def test_a_diff_drive_robot_gets_no_sideways_correction():
    diff = replace(S10, kinematics='diff', limits=replace(S10.limits, max_vy=0.0))
    rig = Rig(robot=diff)
    rig.send(TURN)
    out = rig.send(TURN, 0.03, 0.04)
    assert out.command == Command(pytest.approx(-0.03), 0.0, 0.6)


def test_a_zero_of_the_mux_ends_the_turn():
    rig = Rig()
    rig.send(TURN)
    rig.gate.stopped(rig.t)  # watchdog, e-stop, mode switch
    out = rig.send(TURN, 0.05)  # a new turn: anchored here
    assert out.command.vx == pytest.approx(0.0)
    assert rig.send(TURN, 0.08).command.vx == pytest.approx(-0.03)
    assert not rig.send(Command(math.nan, 0.0, 0.6), 0.08).finite  # dropped: a zero goes out
    assert rig.send(TURN, 0.1).command.vx == pytest.approx(0.0)  # anchored anew


def test_changed_while_running_applies_to_the_next_command():
    rig = Rig()
    rig.send(TURN)
    config = rig.gate.field.config
    rig.gate.field.config = replace(config, pivot_hold=replace(HOLD, gain=2.0))
    assert rig.send(TURN, 0.05).command.vx == pytest.approx(-0.1)
    rig.gate.field.config = replace(config, pivot_hold=HoldConfig())
    assert rig.send(TURN, 0.05).command == TURN and not rig.gate.holding
