"""Release ramp: after the field cut a command, the output grows back at the robot's limits."""

from __future__ import annotations

import math

import numpy as np
import pytest

from dharma_control.core.command import ZERO, Command
from dharma_control.core.config import FieldConfig, MuxConfig
from dharma_control.core.field import FieldState
from dharma_control.core.gate import Gate
from dharma_control.core.ramp import ReleaseRamp
from dharma_control.core.scan import ScanData
from dharma_utils.robot import Limits, RobotProfile

LIM = Limits(max_accel=0.5, max_yaw_accel=1.0)
FULL = Command(0.6, 0.0, 0.3)
N = 360


def ramp() -> ReleaseRamp:
    return ReleaseRamp(LIM, enabled=True)


def test_off_by_default_and_then_a_pass_through():
    assert not FieldConfig().release_ramp
    off = ReleaseRamp(LIM, enabled=False)
    assert off.apply(FULL, ZERO, 0.0) == ZERO
    assert off.apply(FULL, FULL, 0.05) == FULL and not off.active


def test_without_a_cut_the_command_passes_at_once():
    r = ramp()
    assert r.apply(ZERO, ZERO, 0.0) == ZERO
    assert r.apply(FULL, FULL, 0.05) == FULL  # the source's own acceleration
    assert not r.active


def test_after_a_cut_the_output_grows_back_at_the_limits():
    r = ramp()
    assert r.apply(FULL, ZERO, 0.0) == ZERO and r.active  # the field stopped it
    speeds = [r.apply(FULL, FULL, 0.1 * i).speed for i in range(1, 15)]
    assert speeds[0] == pytest.approx(0.05)  # max_accel 0.5 m/s^2 for 0.1 s
    assert np.diff(speeds[:11]) == pytest.approx([0.05] * 10)
    assert speeds[11:] == pytest.approx([0.6] * 3) and not r.active


def test_the_yaw_rate_grows_back_at_max_yaw_accel_and_the_curvature_stays():
    r = ramp()
    r.apply(Command(0.1, 0.0, 0.8), ZERO, 0.0)
    out = r.apply(Command(0.1, 0.0, 0.8), Command(0.1, 0.0, 0.8), 0.1)
    assert out.wz == pytest.approx(0.1) and out.vx == pytest.approx(0.1 * 0.1 / 0.8)


def test_reductions_pass_at_once_while_growing_back():
    r = ramp()
    r.apply(FULL, Command(0.3, 0.0, 0.15), 0.0)
    grown = r.apply(FULL, FULL, 0.1)
    assert (grown.vx, grown.vy, grown.wz) == pytest.approx((0.35, 0.0, 0.175))
    assert r.apply(FULL, ZERO, 0.12) == ZERO
    assert r.apply(ZERO, ZERO, 0.2) == ZERO and not r.active  # the stick released


def test_a_flickering_point_no_longer_gives_the_whole_command_back():
    r = ramp()
    outputs = [r.apply(FULL, FULL if i % 2 else ZERO, 0.05 * i).speed for i in range(8)]
    assert max(outputs) == pytest.approx(0.025)  # 0.05 s at 0.5 m/s^2, then cut again


def test_a_zero_of_the_mux_itself_starts_the_ramp_from_standstill():
    """Watchdog, e-stop, mode switch: a late command after the zero grows from zero."""
    r = ramp()
    assert r.apply(FULL, FULL, 0.0) == FULL and not r.active
    r.stopped(1.0)
    assert r.active
    assert r.apply(FULL, FULL, 1.1).speed == pytest.approx(0.05)
    off = ReleaseRamp(LIM, enabled=False)
    off.stopped(1.0)
    assert not off.active and off.apply(FULL, FULL, 1.1) == FULL


def scan(ranges) -> ScanData:
    return ScanData('base_link', 10.0, -math.pi, 2 * math.pi / N, 4.0, np.asarray(ranges, float))


def test_the_gate_ramps_after_the_field_released_and_reports_the_scale():
    robot = RobotProfile(limits=Limits(max_accel=0.5))
    gate = Gate(robot, MuxConfig(), FieldConfig(release_ramp=True))
    centres = -math.pi + (np.arange(N) + 0.5) * 2 * math.pi / N
    wall = np.where(np.abs(centres) < math.radians(20.0), robot.footprint.front + 0.2, 4.0)
    gate.update_scan(scan(wall), received=10.0)
    cmd = Command(0.5, 0.0, 0.0)
    stopped = gate.apply(cmd, remote=False, received_now=10.0, now=10.0)
    assert stopped.command == ZERO and stopped.field is FieldState.STOP
    gate.update_scan(scan(np.full(N, 4.0)), received=10.1)  # the point is gone
    out = gate.apply(cmd, remote=False, received_now=10.1, now=10.1)
    assert out.field is FieldState.CLEAR and out.command.vx == pytest.approx(0.05)
    assert out.speed_scale == pytest.approx(0.1)
    plain = Gate(robot, MuxConfig(), FieldConfig())
    plain.update_scan(scan(np.full(N, 4.0)), received=10.1)
    assert plain.apply(cmd, remote=False, received_now=10.1, now=10.1).command == cmd
