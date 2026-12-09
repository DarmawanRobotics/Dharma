"""Field options for narrow aisles: the gap beyond a curved stop straight on, REMOTE creep."""

from __future__ import annotations

import itertools
import math

import numpy as np
import pytest

from dharma_control.core.arc import ArcCheck, box_distances
from dharma_control.core.command import Command
from dharma_control.core.config import FieldConfig
from dharma_control.core.field import FieldState, ProtectiveField
from dharma_control.core.scan import ScanState, ScanView
from dharma_utils.math import default_rng
from dharma_utils.robot import Footprint, Limits, RobotProfile
from dharma_utils.safety import arc_poses, separation_speed

# a narrow robot with slow, long braking (the Lynx S10 Pro values: 0.84 x 0.46 m, 0.5 s, 0.5 m/s^2)
FP = Footprint(front=0.42, rear=0.42, half_width=0.23)
LIM = Limits(max_accel=0.5, max_decel=0.5, max_yaw_accel=0.5, reaction_time=0.5)
ROBOT = RobotProfile(footprint=FP, limits=LIM)
TIGHT = {'lateral_margin': 0.07, 'margin': 0.05, 'remote_margin': 0.05, 'yaw_margin': 0.2}
ARC = ProtectiveField(ROBOT, FieldConfig(**TIGHT))
STRAIGHT = ProtectiveField(ROBOT, FieldConfig(arc_extension='straight', **TIGHT))
CREEP = ProtectiveField(ROBOT, FieldConfig(remote_creep_speed=0.1, **TIGHT))


def line(a, b, step: float = 0.01) -> np.ndarray:
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    t = np.linspace(0.0, 1.0, int(np.ceil(np.linalg.norm(b - a) / step)) + 1)[:, None]
    return a + (b - a) * t


def corridor(width: float) -> np.ndarray:
    half = width / 2.0
    return np.vstack((line((-3.0, half), (6.0, half)), line((-3.0, -half), (6.0, -half))))


def wall_ahead(gap: float) -> np.ndarray:
    return line((FP.front + gap, -2.0), (FP.front + gap, 2.0))


def ok(points) -> ScanView:
    return ScanView(ScanState.OK, np.asarray(points, dtype=float).reshape(-1, 2))


def moves_from(field: ProtectiveField, cmd: Command, remote: bool, step: float = 0.005):
    """Return the smallest gap (m) to a wall ahead at which the field lets cmd move."""
    for gap in np.arange(0.0, 1.5, step):
        if field.limit(cmd, ok(wall_ahead(gap)), remote).command.speed > 0.0:
            return float(gap)
    return math.inf


def test_straight_extension_is_off_by_default():
    assert FieldConfig().arc_extension == 'arc' and not ARC.arc.straight
    assert STRAIGHT.arc.straight


def test_an_arc_in_a_narrow_aisle_is_clear_with_the_gap_straight_on():
    """A1: the gap and person allowance beyond the stop no longer swing into the side walls."""
    for cmd in (Command(0.4, 0.0, 0.1), Command(0.4, 0.02, 0.05), Command(0.15, 0.0, 0.3)):
        assert ARC.limit(cmd, ok(corridor(0.9)), remote=False).state is FieldState.LIMITED
        result = STRAIGHT.limit(cmd, ok(corridor(0.9)), remote=False)
        assert result.state is FieldState.CLEAR and result.command == cmd


def test_an_arc_toward_a_wall_still_stops_at_the_same_gap():
    for cmd in (Command(0.3, 0.0, 0.1), Command(0.4, 0.0, -0.2), Command(0.2, 0.1, 0.3)):
        arc, straight = moves_from(ARC, cmd, False), moves_from(STRAIGHT, cmd, False)
        assert straight == pytest.approx(arc, abs=0.006) and 0.3 < arc < 0.4


def test_the_straight_gap_keeps_the_heading_reached_at_the_stop():
    check = ArcCheck(FP, LIM, 0.07, straight=True)
    cmd = Command(0.4, 0.0, 0.5)
    us = np.array([0.2, 0.6, 1.0, 1.4])
    poses = check.poses(cmd, us, 0.6)
    assert poses[:2] == pytest.approx(arc_poses(cmd, us[:2]))
    assert poses[2:, 2] == pytest.approx([0.3, 0.3])
    step = poses[3, :2] - poses[2, :2]
    assert step == pytest.approx(0.4 * 0.4 * np.array([math.cos(0.3), math.sin(0.3)]))
    pure = (Command(0.5, 0.0, 0.0), Command(0.0, 0.0, 0.5))
    assert all(check.scale(c, np.array([[0.6, 0.0]]), 0.1, 0.1) == 1.0 for c in pure)


def test_a_limited_curved_command_fits_its_own_straight_gap():
    """The scale is checked on the slower command itself; its stopping arc touches nothing."""
    rng = default_rng(7)
    commands = [Command(0.6, 0.0, 0.5), Command(0.4, 0.2, -0.6), Command(0.3, -0.1, 0.9)]
    for box, cmd in itertools.product(range(25), commands):
        centre, size = rng.uniform((-0.5, -1.0), (1.8, 1.0)), rng.uniform(0.1, 0.5, 2)
        corners = centre + size * np.array([[-1, -1], [1, -1], [1, 1], [-1, 1], [-1, -1]]) / 2
        points = np.vstack([line(corners[i], corners[i + 1], 0.02) for i in range(4)])
        points = points[~FP.contains(points, 0.05)]
        out = STRAIGHT.limit(cmd, ok(points), remote=False).command
        if out.speed > 1e-6 and abs(out.wz) > 1e-6:
            person = 0.5 * (LIM.reaction_time + STRAIGHT.arc.braking_time(out))
            assert STRAIGHT.arc.fits(out, points, TIGHT['margin'] + person, TIGHT['yaw_margin'])
        braking = LIM.reaction_time + 0.5 * STRAIGHT.arc.braking_time(out)
        poses = arc_poses(out, np.linspace(braking / 40, braking, 40))
        assert np.all(box_distances(FP, FP.half_width, points, poses) > 0.0), (box, cmd)


def test_remote_creep_lets_the_operator_closer_to_a_wall_auto_unchanged():
    """C1: below 0.1 m/s REMOTE keeps 0.115 m to a wall ahead, AUTO the full 0.33 m."""
    cmd = Command(0.3, 0.0, 0.0)
    assert moves_from(CREEP, cmd, True, 0.001) == pytest.approx(0.115, abs=0.002)
    assert moves_from(CREEP, cmd, False, 0.001) == pytest.approx(0.331, abs=0.002)
    assert moves_from(ARC, cmd, True, 0.001) == pytest.approx(0.331, abs=0.002)
    gap = 0.2  # room 0.15 m: below the full allowance h t_r = 0.25 m
    creeping = CREEP.limit(cmd, ok(wall_ahead(gap)), remote=True).command.vx
    assert creeping == pytest.approx(separation_speed(gap - 0.05, 0.5, 0.5, 0.5, 0.1))
    assert 0.02 < creeping < 0.1


def test_remote_creep_changes_nothing_above_the_creep_speed():
    for cmd, gap in ((Command(0.3, 0.0, 0.0), 0.8), (Command(0.3, 0.0, 0.2), 1.0)):
        points = ok(wall_ahead(gap))
        assert CREEP.limit(cmd, points, True).command == ARC.limit(cmd, points, True).command
        assert CREEP.limit(cmd, points, True).command.speed > 0.1
    turning = (Command(0.0, 0.0, 0.5), ok(np.array([[0.25, 0.4]])))
    assert CREEP.limit(*turning, True).command == ARC.limit(*turning, True).command


def test_remote_creep_shrinks_the_person_allowance_of_a_slow_arc():
    """The arc's person term shrinks too: a point the straight path and the turn both pass."""
    wide = {**TIGHT, 'yaw_margin': 1.0}  # the gap beyond the stop set by margin and person
    full = ProtectiveField(ROBOT, FieldConfig(**wide))
    creep = ProtectiveField(ROBOT, FieldConfig(remote_creep_speed=0.1, **wide))
    cmd, points = Command(0.08, 0.0, 0.1), ok([[0.44, 0.47]])
    assert full._translation(cmd, points.points, 0.05, 0.0) == (cmd.vx, cmd.vy)
    assert full._rotation(cmd.wz, points.points) == cmd.wz
    assert full.limit(cmd, points, remote=True).command.speed == 0.0
    assert creep.limit(cmd, points, remote=True).command == cmd
    assert creep.limit(cmd, points, remote=False).command.speed == 0.0  # AUTO: never


def test_remote_creep_on_a_partly_blind_scan_too():
    """REMOTE with a blind sector behind: the seen wall ahead is creeping distance as well."""
    behind = np.array([math.pi])
    view = ScanView(ScanState.BLIND, wall_ahead(0.2), 1, 'x', behind, 2 * math.pi / 360)
    assert ARC.limit(Command(0.1, 0.0, 0.0), view, remote=True).command.speed == 0.0
    assert CREEP.limit(Command(0.1, 0.0, 0.0), view, remote=True).command.speed > 0.02


S10_NOW = {'lateral_margin': 0.06, 'margin': 0.07, 'remote_margin': 0.05, 'yaw_margin': 0.15}
STEER = ProtectiveField(
    ROBOT, FieldConfig(arc_extension='straight', steer_straight=True, **S10_NOW)
)
NO_STEER = ProtectiveField(ROBOT, FieldConfig(arc_extension='straight', **S10_NOW))


@pytest.mark.parametrize('remote', [False, True])
def test_steering_in_a_corridor_drives_on(remote):
    # a 0.66 m corridor, clear ahead: a little steering no longer holds the robot
    cmd = Command(0.4, 0.0, 0.1)
    held = NO_STEER.limit(cmd, ok(corridor(0.66)), remote).command
    out = STEER.limit(cmd, ok(corridor(0.66)), remote)
    assert held.vx < cmd.vx or held.wz != cmd.wz  # before: limited
    assert out.command.vx == pytest.approx(0.4) and out.state is not FieldState.STOP


def test_steer_straight_keeps_the_wall_ahead_and_the_turn_in_place():
    # the lane ahead still stops it; a turn in place is still held by the room to turn
    cmd = Command(0.4, 0.0, 0.1)
    assert STEER.limit(cmd, ok(wall_ahead(0.05)), False).command.vx == 0.0
    spin = Command(0.0, 0.0, 0.4)
    assert (
        STEER.limit(spin, ok(corridor(0.66)), False).command
        == NO_STEER.limit(spin, ok(corridor(0.66)), False).command
    )


def test_steer_straight_is_off_by_default():
    assert FieldConfig().steer_straight is False


def test_sizes_change_while_running():
    # a new configuration (field.lateral_margin set at run time) reaches the arc check too
    field = ProtectiveField(ROBOT, FieldConfig(**TIGHT))
    assert field.arc.lateral_margin == pytest.approx(0.07)
    wider = FieldConfig(**{**TIGHT, 'lateral_margin': 0.2, 'margin': 0.3})
    field.config = wider
    assert field.arc.lateral_margin == pytest.approx(0.2)
    assert field.settings() == {
        'margin': 0.3,
        'remote_margin': 0.05,
        'lateral_margin': 0.2,
        'yaw_margin': 0.2,
        'in_remote': True,
    }
    # wider sides: a corridor the tight field drives through now limits the robot
    cmd = Command(0.4, 0.0, 0.0)
    assert ARC.limit(cmd, ok(corridor(0.66)), False).command == cmd
    assert field.limit(cmd, ok(corridor(0.66)), False).command != cmd
