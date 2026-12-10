"""Static and moving obstacles (field.static_*, perception/safety_moving)."""

from __future__ import annotations

from dataclasses import replace
import math

import numpy as np
import pytest

from dharma_control.core.command import ZERO, Command
from dharma_control.core.config import FieldConfig
from dharma_control.core.field import FieldState, ProtectiveField
from dharma_control.core.scan import ScanData, ScanMonitor, ScanState, ScanView
from dharma_control.core.static import arc_scale, static_distance, static_size
from dharma_control.core.zones import SEEN, STOP, field_view
from dharma_utils.math import default_rng
from dharma_utils.robot import Body, Footprint, Limits, RobotProfile

# the Lynx S10 Pro: 0.84 x 0.46 m, 0.5 s, 0.5 m/s^2, its stack's field sizes
FP = Footprint(front=0.42, rear=0.42, half_width=0.23)
LIM = Limits(max_accel=0.5, max_decel=0.5, max_yaw_accel=0.5, reaction_time=0.5)
ROBOT = RobotProfile(footprint=FP, limits=LIM)
S10 = {
    'margin': 0.07,
    'remote_margin': 0.05,
    'lateral_margin': 0.07,
    'yaw_margin': 0.15,
    'arc_extension': 'straight',
    'steer_straight': True,
}
STATIC = {
    'static_enabled': True,
    'static_margin': 0.03,
    'static_lateral_margin': 0.02,
    'static_min_gap': 0.02,
}
ON = ProtectiveField(ROBOT, FieldConfig(**S10, **STATIC))
OFF = ProtectiveField(ROBOT, FieldConfig(**S10))  # today's field
N = 72


def line(a, b, step: float = 0.01) -> np.ndarray:
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    t = np.linspace(0.0, 1.0, int(np.ceil(np.linalg.norm(b - a) / step)) + 1)[:, None]
    return a + (b - a) * t


def side_wall(gap: float) -> np.ndarray:
    """A wall along the left side of the body, gap (m) beside it, from behind to far ahead."""
    return line((-3.0, FP.half_width + gap), (6.0, FP.half_width + gap))


def corridor(half: float) -> np.ndarray:
    return np.vstack((line((-3.0, half), (6.0, half)), line((-3.0, -half), (6.0, -half))))


def view(moving=(), static=()) -> ScanView:
    """An OK view of moving and static points (a split as the scan monitor makes it)."""
    m = np.asarray(moving, dtype=float).reshape(-1, 2)
    s = np.asarray(static, dtype=float).reshape(-1, 2)
    mask = np.repeat([False, True], [len(m), len(s)])
    return ScanView(ScanState.OK, np.vstack((m, s)), static=mask)


def unsplit(points) -> ScanView:
    return ScanView(ScanState.OK, np.asarray(points, dtype=float).reshape(-1, 2))


def scan(ranges, stamp: float = 10.0, **changes) -> ScanData:
    data = ScanData('base_link', stamp, -math.pi, 2 * math.pi / len(ranges), 4.0, np.array(ranges))
    return replace(data, **changes)


# a wall 4 cm beside the body ---------------------------------------------------------------


@pytest.mark.parametrize('remote', [False, True])
def test_the_robot_drives_along_a_static_wall_4cm_beside_with_the_feature_on(remote):
    cmd = Command(0.25, 0.0, 0.0)  # below static_slow_speed: nothing else limits it
    result = ON.limit(cmd, view(static=side_wall(0.04)), remote)
    assert result.state is FieldState.CLEAR and result.command == cmd


@pytest.mark.parametrize('remote', [False, True])
def test_the_same_wall_stops_the_robot_with_the_feature_off(remote):
    cmd = Command(0.25, 0.0, 0.0)
    assert OFF.limit(cmd, view(static=side_wall(0.04)), remote).command == ZERO  # split unused
    assert OFF.limit(cmd, unsplit(side_wall(0.04)), remote).command == ZERO


@pytest.mark.parametrize('remote', [False, True])
def test_a_moving_obstacle_at_the_same_place_stops_the_robot(remote):
    cmd = Command(0.25, 0.0, 0.0)
    assert ON.limit(cmd, view(moving=side_wall(0.04)), remote).command == ZERO


def test_static_margins_are_not_inside_the_wall():
    """Closer than static_lateral_margin, a static wall ahead still stops the robot."""
    assert ON.limit(Command(0.25, 0.0, 0.0), view(static=side_wall(0.015)), False).command == ZERO
    assert ON.limit(Command(0.25, 0.0, 0.0), view(static=side_wall(0.025)), False).command != ZERO


# moving obstacles keep every rule ----------------------------------------------------------


def test_moving_obstacles_keep_todays_limits():
    wall = line((1.2, -2.0), (1.2, 2.0))
    for cmd in (Command(0.8, 0.0, 0.0), Command(0.5, 0.0, 0.3), Command(0.0, 0.0, 0.8)):
        for remote in (False, True):
            today = OFF.limit(cmd, unsplit(wall), remote)
            assert ON.limit(cmd, view(moving=wall), remote) == today


def test_a_moving_obstacle_behind_a_static_one_keeps_its_person_allowance():
    """A static post near the lane does not hide a person further out from the moving rules."""
    person = [(1.0, 0.0)]
    cmd = Command(0.6, 0.0, 0.0)
    alone = OFF.limit(cmd, unsplit(person), False).command
    both = ON.limit(cmd, view(moving=person, static=side_wall(0.04)), False).command
    assert both.vx == pytest.approx(min(alone.vx, ON.config.static_slow_speed))
    assert alone.vx < 0.3  # the person allowance holds the robot below the static cap here


def test_a_static_wall_ahead_is_approached_to_its_own_gap_without_the_person_allowance():
    def nearest(field, static: bool) -> float:
        cmd = Command(0.1, 0.0, 0.0)
        for gap in np.arange(0.0, 1.0, 0.005):
            wall = line((FP.front + gap, -1.0), (FP.front + gap, 1.0))
            v = view(static=wall) if static else view(moving=wall)
            if field.limit(cmd, v, False).command.speed > 0.0:
                return float(gap)
        return math.inf

    static, moving = nearest(ON, True), nearest(ON, False)
    assert static < 0.06  # 0.03 + the robot's own stop
    assert moving > 0.3  # the person allowance on top
    assert nearest(OFF, True) == pytest.approx(moving)


# the speed cap near a static obstacle -----------------------------------------------------


def test_the_speed_is_capped_while_a_static_obstacle_is_near_the_body():
    cmd = Command(0.8, 0.0, 0.0)
    near = ON.limit(cmd, view(static=[(0.0, FP.half_width + 0.3)]), False)
    assert near.state is FieldState.LIMITED and near.command.vx == pytest.approx(0.3)
    far = ON.limit(cmd, view(static=[(0.0, FP.half_width + 0.6)]), False)
    assert far.state is FieldState.CLEAR and far.command == cmd  # released beyond the distance
    moving = ON.limit(cmd, view(moving=[(0.0, FP.half_width + 0.3)]), False)
    assert moving.command == cmd  # a moving obstacle beside the lane: today's rules only


def test_the_cap_keeps_the_curve_and_leaves_slower_commands_and_turns_alone():
    point = [(-0.3, -(FP.half_width + 0.3))]
    curve = ON.limit(Command(0.6, 0.0, 0.3), view(static=point), False).command
    assert curve.speed == pytest.approx(0.3) and curve.wz == pytest.approx(0.15)
    slow = Command(0.2, 0.0, 0.0)
    assert ON.limit(slow, view(static=point), False).command == slow
    turn = Command(0.0, 0.0, 0.5)
    assert ON.limit(turn, view(static=[(0.0, 1.0)]), False).command == turn


def test_the_cap_counts_the_parts_of_the_body_and_can_be_off():
    guard = Body(boxes=(0.44, 0.53, -0.07, 0.07, 0.30, 0.40))  # the front LiDAR guard
    field = ProtectiveField(RobotProfile(footprint=FP, body=guard, limits=LIM), ON.config)
    ahead = [(0.53 + 0.45, 0.0)]  # 0.45 m from the guard tip, 0.56 from the body
    assert static_distance(field.footprint, np.array(ahead)) == pytest.approx(0.45)
    back = Command(-0.8, 0.0, 0.0)  # away from it: only the cap limits
    assert field.limit(back, view(static=ahead), False).command.vx == pytest.approx(-0.3)
    assert ON.limit(back, view(static=ahead), False).command == back  # no guard: 0.56 m
    off = ProtectiveField(ROBOT, replace(ON.config, static_slow_distance=0.0))
    cmd = Command(0.8, 0.0, 0.0)
    assert off.limit(cmd, view(static=[(0.0, FP.half_width + 0.1)]), False).command == cmd


# turning near static obstacles -------------------------------------------------------------


def test_a_curve_in_a_static_corridor_is_checked_with_the_static_margins():
    """0.66 m between static walls: the curve fits its static gap, not the person's."""
    walls = corridor(FP.half_width + 0.10)
    cmd = Command(0.3, 0.0, 0.15)
    assert ON.limit(cmd, view(static=walls), False).command == cmd
    moving = ON.limit(cmd, view(moving=walls), False).command
    assert moving == Command(0.3, 0.0, 0.0)  # steer_straight: straight on, the turn refused
    assert OFF.limit(cmd, view(static=walls), False).command == moving


def test_a_turn_in_place_keeps_its_room_for_static_obstacles():
    """Drift, front gap and yaw_margin are the body's own motion: the same for both kinds."""
    beside = [(0.25, 0.4)]
    for wz in (1.0, -1.0, 0.3):
        cmd = Command(0.0, 0.0, wz)
        static = ON.limit(cmd, view(static=beside), False).command
        assert static == ON.limit(cmd, view(moving=beside), False).command


def test_a_straight_extension_fits_both_kinds_after_a_cut():
    """With arc_extension straight the scaled curve fits the moving and the static points."""
    rng, yaw, cut = default_rng(7), ON.config.yaw_margin, 0
    for _ in range(200):
        moving = rng.uniform((-0.5, -1.5), (2.0, 1.5), size=(3, 2))
        static = rng.uniform((-0.5, -1.5), (2.0, 1.5), size=(3, 2))
        moving = moving[~FP.contains(moving)]
        static = static[~FP.contains(static)]
        cmd = Command(rng.uniform(0.2, 0.8), 0.0, rng.choice([-1.0, 1.0]) * rng.uniform(0.2, 0.8))
        scale = arc_scale((ON.arc, ON.static_arc), cmd, moving, 0.3, static, 0.03, yaw)
        if 0.0 < scale < 1.0:
            cut += 1
            out = cmd.scaled(scale)
            assert ON.arc.fits(out, moving, 0.3, yaw)
            assert ON.static_arc.fits(out, static, 0.03, yaw)
    assert cut > 10


# sizes and floors --------------------------------------------------------------------------


def test_static_sizes_default_to_the_moving_ones_and_never_exceed_them():
    cfg = FieldConfig()
    assert not cfg.static_enabled
    assert cfg.static_margin < 0 and cfg.static_lateral_margin < 0 and cfg.static_min_gap < 0
    assert static_size(-1.0, 0.07) == 0.07 and static_size(0.2, 0.07) == 0.07
    assert static_size(0.03, 0.07) == 0.03
    field = ProtectiveField(ROBOT, replace(ON.config, static_lateral_margin=-1.0))
    assert field.static_arc.lateral_margin == pytest.approx(0.07)


def test_static_sizes_are_floored_by_static_min_gap_or_else_min_gap():
    cfg = replace(ON.config, min_gap=0.08, static_min_gap=-1.0)
    field = ProtectiveField(ROBOT, cfg)
    assert field.config.static_margin == pytest.approx(0.08)
    assert field.static_arc.lateral_margin == pytest.approx(0.08)
    floored = {'static_margin', 'static_lateral_margin', 'margin', 'lateral_margin'}
    assert set(field.raised) == floored
    assert set(field.settings()['raised']) == {'margin', 'lateral_margin'}  # the app's sizes
    own = ProtectiveField(ROBOT, replace(cfg, static_min_gap=0.02))
    assert own.config.static_margin == pytest.approx(0.03)
    assert own.static_arc.lateral_margin == pytest.approx(0.02)


def test_the_feature_off_or_without_a_split_is_todays_field():
    scene = np.vstack((side_wall(0.04), line((0.9, -1.0), (0.9, 1.0))))
    commands = (Command(0.6, 0.0, 0.0), Command(0.3, 0.1, 0.2), Command(0.0, 0.0, 0.7))
    for cmd in commands:
        for remote in (False, True):
            today = OFF.limit(cmd, unsplit(scene), remote)
            assert ON.limit(cmd, unsplit(scene), remote) == today  # no safety_moving
            split = view(static=scene)
            assert OFF.limit(cmd, split, remote) == today  # field.static_enabled false
            broken = replace(split, static=split.static[:-1])  # not parallel to the points
            assert ON.limit(cmd, broken, remote) == today


# the scan monitor: pairing safety_moving with its scan -----------------------------------------


def monitor(scan_ranges, moving_ranges, moving_stamp=10.0, received=(0.0, 0.0), **changes):
    m = ScanMonitor('base_link', FieldConfig())
    m.update_moving(scan(moving_ranges, moving_stamp, **changes), received[1])
    m.update(scan(scan_ranges), received[0])
    return m


def test_a_sector_nearer_in_the_scan_is_static_and_a_moving_one_behind_it_counts_too():
    s = [4.0] * N
    m = [4.0] * N
    s[0], m[0] = 1.0, 1.0  # moving
    s[10] = 0.5  # static, nothing behind it
    s[20], m[20] = 0.5, 1.5  # static, a moving obstacle behind it
    s[30] = m[30] = math.nan  # blocked, copied
    v = monitor(s, m).view(0.1, 10.05)
    assert v.state is ScanState.BLIND and v.static is not None
    assert len(v.points) == 4 and int(v.static.sum()) == 2
    radii = np.hypot(v.points[:, 0], v.points[:, 1])
    assert sorted(radii[v.static]) == pytest.approx([0.5, 0.5])
    assert sorted(radii[~v.static]) == pytest.approx([1.0, 1.5])


def test_the_same_scan_in_both_is_all_moving():
    s = [4.0] * N
    s[5] = 0.8
    v = monitor(s, s).view(0.1, 10.05)
    assert v.state is ScanState.OK and v.static is not None and not v.static.any()


@pytest.mark.parametrize(
    ('case', 'kwargs', 'problem'),
    [
        ('older', {'moving_stamp': 9.9}, ''),
        ('newer', {'moving_stamp': 10.1}, ''),
        ('frame', {'frame_id': 'odom'}, 'frame'),
        ('sectors', {'angle_increment': 2 * math.pi / N * 1.01}, 'differs'),
        ('range_max', {'range_max': 5.0}, 'differs'),
    ],
)
def test_a_safety_moving_that_does_not_fit_its_scan_leaves_every_obstacle_moving(
    case, kwargs, problem
):
    s = [4.0] * N
    s[3] = 0.6
    m = monitor(s, [4.0] * N, **kwargs)
    v = m.view(0.1, 10.05)
    assert v.static is None and len(v.points) == 1, case
    assert problem in m.moving_problem and bool(m.moving_problem) == bool(problem)


def test_a_safety_moving_nearer_than_its_scan_or_blocked_elsewhere_is_not_used():
    s, nearer, blocked = [4.0] * N, [4.0] * N, [4.0] * N
    s[3] = 0.6
    nearer[3], nearer[4] = 0.6, 1.0
    blocked[3], blocked[9] = 0.6, math.nan
    for moving, problem in ((nearer, 'nearer'), (blocked, 'blocked')):
        m = monitor(s, moving)
        assert m.view(0.1, 10.05).static is None and problem in m.moving_problem


def test_a_missing_or_stale_safety_moving_leaves_every_obstacle_moving():
    s = [4.0] * N
    s[3] = 0.6
    missing = ScanMonitor('base_link', FieldConfig())
    missing.update(scan(s), 0.0)
    assert missing.view(0.1, 10.05).static is None and not missing.split
    # received long before its scan (beyond field.scan_timeout_sec): not used
    stale = monitor(s, [4.0] * N, received=(0.6, 0.0))
    assert stale.split and stale.view(0.7, 10.05).static is None
    assert monitor(s, [4.0] * N, received=(0.3, 0.0)).view(0.4, 10.05).static is not None
    # the next scan without its safety_moving: every obstacle moving until it comes
    paired = monitor(s, [4.0] * N)
    paired.update(scan(s, 10.1), 0.1)
    assert paired.view(0.15, 10.15).static is None
    paired.update_moving(scan([4.0] * N, 10.1), 0.12)
    assert paired.view(0.15, 10.15).static is not None


def test_a_stale_scan_hides_the_split_too():
    s = [4.0] * N
    s[3] = 0.6
    v = monitor(s, [4.0] * N).view(0.6, 10.05)
    assert v.state is ScanState.STALE and v.static is None


# the field view ----------------------------------------------------------------------------


def test_the_field_view_flags_static_points_parallel_to_points():
    v = view(moving=[(1.2, 0.0)], static=[(0.0, FP.half_width + 0.04), (2.0, 1.0)])
    out = field_view(ON, Command(0.25, 0.0, 0.0), v, False, FieldState.CLEAR)
    assert out['static'] == [False, True, True]
    assert len(out['static']) == len(out['points'])
    beside = out['points'][1]
    assert beside[2] == SEEN  # 4 cm beside: outside the static lane
    moving = field_view(ON, Command(0.25, 0.0, 0.0), view(moving=[(0.0, FP.half_width + 0.04)]),
                        False, FieldState.STOP)  # fmt: skip
    assert moving['points'][0][2] == STOP and moving['static'] == [False]
    keys = {'t', 'state', 'speed', 'heading', 'stop', 'limited', 'stop_zone', 'limited_zone'}
    assert keys | {'points', 'blind', 'sector', 'settings', 'static'} == set(out)


def test_the_field_view_has_no_static_key_without_a_fresh_split_or_the_feature():
    points = [(1.2, 0.0), (0.0, 0.5)]
    cmd = Command(0.25, 0.0, 0.0)
    assert 'static' not in field_view(ON, cmd, unsplit(points), False, FieldState.CLEAR)
    assert 'static' not in field_view(OFF, cmd, view(static=points), False, FieldState.CLEAR)
    broken = replace(view(static=points), static=np.array([True]))
    assert 'static' not in field_view(ON, cmd, broken, False, FieldState.CLEAR)
    stale = ScanView(ScanState.STALE, np.empty((0, 2)))
    assert 'static' not in field_view(ON, cmd, stale, False, FieldState.STALE)
