"""Release ramp: after a cut the output grows back from the robot's speed at the robot's limits."""

from __future__ import annotations

import numpy as np
import pytest

from dharma_control.core.command import ZERO, Command
from dharma_control.core.config import FieldConfig
from dharma_control.core.ramp import STEP_MAX_SEC, ReleaseRamp
from dharma_utils.robot import Limits

LIM = Limits(max_accel=0.5, max_decel=0.5, max_yaw_accel=1.0)
FULL = Command(0.6, 0.0, 0.3)
GO = Command(0.6, 0.0, 0.0)
PERIOD = 0.05  # 20 Hz commands


def ramp() -> ReleaseRamp:
    return ReleaseRamp(LIM, enabled=True)


def send(r: ReleaseRamp, wanted: Command, allowed: Command, now: float) -> Command:
    """Return the output for wanted the field allowed, noted as sent (the gate's sequence)."""
    out = r.limit(allowed, now)
    r.sent(wanted, out, now)
    return out


def cruise(r: ReleaseRamp, cmd: Command = GO, seconds: float = 3.0) -> float:
    """Drive cmd at 20 Hz from t = 0 until the estimate reaches it; return the time."""
    t = 0.0
    while t < seconds:
        assert send(r, cmd, cmd, t) == cmd
        t += PERIOD
    assert r.speed == pytest.approx((cmd.speed, abs(cmd.wz)))
    return t


def test_off_by_default_and_then_a_pass_through():
    assert not FieldConfig().release_ramp
    off = ReleaseRamp(LIM, enabled=False)
    assert send(off, FULL, ZERO, 0.0) == ZERO
    off.stopped(0.02)
    assert send(off, FULL, FULL, 0.05) == FULL and not off.active


def test_without_a_cut_the_command_passes_at_once():
    r = ramp()
    assert send(r, ZERO, ZERO, 0.0) == ZERO
    assert send(r, FULL, FULL, 0.05) == FULL  # the source's own acceleration
    assert not r.active


def test_after_a_cut_from_standstill_the_output_grows_back_at_the_limits():
    r = ramp()
    assert send(r, FULL, ZERO, 0.0) == ZERO and r.active  # the field stopped it
    speeds = [send(r, FULL, FULL, 0.1 * i).speed for i in range(1, 15)]
    assert speeds[0] == pytest.approx(0.05)  # max_accel 0.5 m/s^2 for 0.1 s
    assert np.diff(speeds[:11]) == pytest.approx([0.05] * 10)
    assert speeds[11:] == pytest.approx([0.6] * 3) and not r.active


def test_the_yaw_rate_grows_back_at_max_yaw_accel_and_the_curvature_stays():
    r = ramp()
    send(r, Command(0.1, 0.0, 0.8), ZERO, 0.0)
    out = send(r, Command(0.1, 0.0, 0.8), Command(0.1, 0.0, 0.8), 0.1)
    assert out.wz == pytest.approx(0.1) and out.vx == pytest.approx(0.1 * 0.1 / 0.8)


def test_reductions_pass_at_once_while_growing_back():
    r = ramp()
    send(r, GO, Command(0.3, 0.0, 0.0), 0.0)  # LIMITED from standstill
    assert send(r, GO, GO, 0.1) == Command(0.3, 0.0, 0.0)  # never below the last output
    for i in range(2, 12):  # the robot reached 0.3 m/s at 0.6 s; then one step above it
        out = send(r, GO, GO, 0.1 * i)
    assert out.speed == pytest.approx(0.3 + 0.5 * 0.1 * (i - 5))
    assert send(r, GO, ZERO, 1.12) == ZERO and r.active


def test_a_brief_cut_gives_the_speed_back_from_where_the_robot_is():
    """The branch restarted from zero after every cut; the robot had barely slowed down."""
    r = ramp()
    t = cruise(r)
    send(r, GO, ZERO, t)  # a point in the lane for two commands (0.1 s)
    send(r, GO, ZERO, t + PERIOD)
    out = send(r, GO, GO, t + 2 * PERIOD)
    # the robot braked 0.1 s at max_decel: 0.55 m/s; one 20 Hz step of max_accel on top
    assert out.speed == pytest.approx(0.6 - 0.05 + 0.025)
    assert send(r, GO, GO, t + 3 * PERIOD) == GO and not r.active


def test_a_flickering_field_keeps_the_robot_going():
    """STOP and CLEAR every 50 ms: the output keeps near the command, it does not crawl."""
    r = ramp()
    t = cruise(r)
    released = []
    for i in range(40):
        out = send(r, GO, ZERO if i % 2 == 0 else GO, t + i * PERIOD)
        if i % 2:
            released.append(out.speed)
    assert min(released) > 0.55  # the branch's ramp: at most 0.025 m/s
    limited = Command(0.3, 0.0, 0.0)
    for i in range(40):  # LIMITED and CLEAR: back from the robot's speed, not from the cut
        out = send(r, GO, limited if i % 2 == 0 else GO, t + (40 + i) * PERIOD)
    assert out.speed > 0.55


def test_after_a_long_stop_the_output_grows_from_standstill():
    r = ramp()
    t = cruise(r)
    for i in range(40):  # 2 s of STOP: the robot stood still after 1.2 s
        send(r, GO, ZERO, t + i * PERIOD)
    assert r.speed == (0.0, 0.0)
    assert send(r, GO, GO, t + 40 * PERIOD).speed == pytest.approx(0.5 * PERIOD)


def test_a_zero_of_the_mux_itself_is_a_cut():
    """Watchdog, e-stop, mode switch: the robot brakes, the next motion grows from its speed."""
    r = ramp()
    t = cruise(r)
    for i in range(30):  # the hold timer's zeros for 1.5 s
        r.stopped(t + i * PERIOD)
    assert r.active and r.speed == (0.0, 0.0)
    assert send(r, GO, GO, t + 30 * PERIOD).speed == pytest.approx(0.5 * PERIOD)


def test_neutral_commands_keep_the_cut():
    """Re-arming sends neutral commands (and a released stick): the next push still grows."""
    r = ramp()
    t = cruise(r)
    r.stopped(t)  # e-stop released or mode switched: the mux's own zero
    for i in range(1, 31):  # the arbiter's zeros for the neutral commands, then the stick idle
        assert send(r, ZERO, ZERO, t + i * PERIOD) == ZERO
    assert r.active  # the branch forgot the cut here: the first push went out in full
    assert send(r, GO, GO, t + 31 * PERIOD).speed == pytest.approx(0.5 * PERIOD)


def test_a_late_command_grows_one_step_at_most():
    """A command 2 s after the watchdog's zero grows as after STEP_MAX_SEC, not 2 s."""
    r = ramp()
    t = cruise(r)
    r.stopped(t)
    out = send(r, GO, GO, t + 2.0)  # the branch: 0.5 m/s^2 x 2 s, the whole command
    assert out.speed == pytest.approx(0.5 * STEP_MAX_SEC)
