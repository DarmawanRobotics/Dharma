"""The release ramp as the mux runs it: the gate, the arbiter and the mux's own zeros."""

from __future__ import annotations

import math

import numpy as np
import pytest

from dharma_control.core.arbiter import NAV, Arbiter, Mode
from dharma_control.core.command import ZERO, Command
from dharma_control.core.config import FieldConfig, MuxConfig
from dharma_control.core.field import FieldState
from dharma_control.core.gate import Gate
from dharma_control.core.ramp import STEP_MAX_SEC
from dharma_control.core.scan import ScanData
from dharma_utils.robot import Footprint, Limits, RobotProfile

N = 360
GO = Command(0.5, 0.0, 0.0)
PERIOD = 0.05  # 20 Hz commands
# the Lynx S10 Pro of dharma_robots: 0.84 x 0.46 m, assumed 0.5 m/s^2, 0.5 rad/s^2, 0.5 s
S10 = RobotProfile(
    footprint=Footprint(front=0.42, rear=0.42, half_width=0.23),
    limits=Limits(
        max_vx=1.0,
        max_vy=0.4,
        max_wz=1.0,
        max_accel=0.5,
        max_decel=0.5,
        max_yaw_accel=0.5,
        reaction_time=0.5,
    ),
)
NARROW = {'lateral_margin': 0.07, 'margin': 0.05, 'remote_margin': 0.05, 'yaw_margin': 0.2}
STEP = 0.5 * STEP_MAX_SEC  # S10 max_accel over the longest growth step


def scan(stamp: float, ranges=None) -> ScanData:
    r = np.full(N, 4.0) if ranges is None else np.asarray(ranges, dtype=float)
    return ScanData('base_link', stamp, -math.pi, 2 * math.pi / N, 4.0, r)


def box_ranges(cx: float, cy: float, sx: float, sy: float) -> np.ndarray:
    """Return the sector ranges of the outline of a box (centre, size) in the robot frame."""
    corners = np.array([cx, cy]) + np.array([[-sx, -sy], [sx, -sy], [sx, sy], [-sx, sy]]) / 2
    edges = [np.linspace(corners[i], corners[(i + 1) % 4], 200) for i in range(4)]
    points = np.vstack(edges)
    width = 2 * math.pi / N
    index = np.floor((np.arctan2(points[:, 1], points[:, 0]) + math.pi) / width).astype(int) % N
    ranges = np.full(N, 4.0)
    np.minimum.at(ranges, index, np.hypot(points[:, 0], points[:, 1]))
    return ranges


class Mux:
    """Arbiter and gate wired as control_mux_node wires them, on a clock of its own."""

    def __init__(self, robot: RobotProfile = S10, **field):
        self.t = 100.0
        self.config = MuxConfig(remote_sources=('handheld',))
        self.arb = Arbiter(self.config, self.t)
        self.gate = Gate(robot, self.config, FieldConfig(release_ramp=True, **field))
        self.zero()  # the node publishes one at start

    def zero(self):
        """control_mux_node._publish_zero: watchdog, e-stop, mode switch, shutdown."""
        self.gate.ramp.stopped(self.t)

    def tick(self, dt: float = PERIOD):
        self.t += dt
        self.gate.update_scan(scan(self.t), self.t)
        if self.arb.tick(self.t):
            self.zero()

    def forward(self, source: str, cmd: Command) -> Command | None:
        """control_mux_node._forward: what reaches cmd_vel (None: ignored)."""
        out = self.arb.on_command(source, cmd, self.t)
        if out is None:
            return None
        return self.gate.apply(out, self.arb.mode is Mode.REMOTE, self.t, self.t).command

    def drive(self, source: str, cmd: Command, seconds: float) -> Command | None:
        out = None
        for _ in range(round(seconds / PERIOD)):
            self.tick()
            out = self.forward(source, cmd)
        return out


def driving() -> Mux:
    """Return a mux in AUTO with navigation armed and the robot at GO for 2 s."""
    mux = Mux()
    for _ in range(15):
        mux.tick()  # navigation quiet for nav_timeout_sec: armed
    assert mux.drive(NAV, GO, 2.0) == GO
    return mux


def test_the_gate_ramps_after_the_field_released_and_reports_the_scale():
    robot = RobotProfile(limits=Limits(max_accel=0.5))
    gate = Gate(robot, MuxConfig(), FieldConfig(release_ramp=True))
    centres = -math.pi + (np.arange(N) + 0.5) * 2 * math.pi / N
    wall = np.where(np.abs(centres) < math.radians(20.0), robot.footprint.front + 0.2, 4.0)
    gate.update_scan(scan(10.0, wall), received=10.0)
    cmd = Command(0.5, 0.0, 0.0)
    stopped = gate.apply(cmd, remote=False, received_now=10.0, now=10.0)
    assert stopped.command == ZERO and stopped.field is FieldState.STOP
    gate.update_scan(scan(10.1), received=10.1)  # the point is gone
    out = gate.apply(cmd, remote=False, received_now=10.1, now=10.1)
    assert out.field is FieldState.CLEAR and out.command.vx == pytest.approx(0.05)
    assert out.speed_scale == pytest.approx(0.1)
    plain = Gate(robot, MuxConfig(), FieldConfig())
    plain.update_scan(scan(10.1), received=10.1)
    assert plain.apply(cmd, remote=False, received_now=10.1, now=10.1).command == cmd


def test_after_a_mode_switch_and_rearming_the_operator_starts_from_standstill():
    """The neutral commands that re-arm the source no longer forget the mux's zero."""
    mux = driving()
    assert mux.arb.set_mode('remote', 'handheld', mux.t).changed
    mux.zero()
    for _ in range(30):  # the robot brakes to standstill; then the handheld re-arms
        mux.tick()
    for _ in range(3):
        mux.tick()
        assert mux.forward('handheld', ZERO) == ZERO
    assert mux.arb.armed
    mux.tick()
    assert mux.forward('handheld', GO).speed == pytest.approx(0.5 * PERIOD)  # not all of GO


def test_after_an_estop_release_navigation_starts_from_standstill():
    mux = driving()
    mux.zero()
    mux.arb.engage('service')
    for _ in range(20):  # the hold timer streams zero while navigation keeps commanding
        mux.tick()
        mux.zero()
        assert mux.forward(NAV, GO) is None
    assert mux.arb.release(mux.t).changed
    mux.zero()
    for _ in range(3):  # navigation re-arms with neutral commands
        mux.tick()
        assert mux.forward(NAV, ZERO) == ZERO
    assert mux.arb.armed
    mux.tick()
    assert mux.forward(NAV, GO).speed == pytest.approx(0.5 * PERIOD)  # the branch: all of GO


def test_a_late_command_after_the_watchdog_zero_grows_from_standstill():
    mux = driving()
    for _ in range(40):  # navigation silent for 2 s: the watchdog's one zero
        mux.tick()
    assert mux.gate.ramp.active
    assert mux.forward(NAV, GO).speed == pytest.approx(STEP)  # the branch: all of GO


def test_a_dropped_command_is_a_zero_for_the_robot():
    """A non-finite command leaves as a zero: the ramp follows it like any other."""
    mux = driving()
    out = mux.forward(NAV, Command(math.nan, 0.0, 0.0))
    assert out == ZERO and mux.gate.ramp.active
    mux.t += 1.5  # nothing else arrives (no watchdog tick): the robot stands still
    mux.gate.update_scan(scan(mux.t), mux.t)
    assert mux.forward(NAV, GO).speed == pytest.approx(STEP)  # the branch: all of GO


def test_a_ramped_command_is_one_the_field_lets_through():
    """Straight on, a slower curve stops at another heading: the field checks it again."""
    field = FieldConfig(arc_extension='straight', release_ramp=True, **NARROW)
    gate = Gate(S10, MuxConfig(), field)
    ranges = box_ranges(0.27, 0.79, 0.32, 0.26)  # a box ahead on the left
    cmd, t = Command(0.9, 0.15, 0.9), 10.0
    for _ in range(60):  # the robot drives the curve for 3 s
        gate.update_scan(scan(t, ranges), t)
        assert gate.apply(cmd, False, t, t).command == cmd
        t += PERIOD
    gate.ramp.stopped(t)  # two zeros of the mux (a stale flap)
    gate.ramp.stopped(t + PERIOD)
    t += 2 * PERIOD
    gate.update_scan(scan(t, ranges), t)
    out = gate.apply(cmd, False, t, t)
    assert out.command.speed < cmd.speed  # the ramp: the whole command is clear
    assert gate.field.limit(out.command, gate.view(t, t), False).command == out.command
    assert out.field is FieldState.LIMITED  # the field holds the robot: the status says so
