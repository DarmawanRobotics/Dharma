"""Static obstacles: narrow static corridors, wide shifts past static boxes, the way back."""

from __future__ import annotations

import math

import numpy as np
import pytest
from rig import Rig, person
from sim import block, line, route_of, straight_route

from dharma_navigation.core.config.follower import FollowerConfig, SafetyConfig, SpeedConfig
from dharma_navigation.core.config.shift import BacktrackConfig, PathShiftConfig
from dharma_navigation.core.shift.path_shift import PathShift
from dharma_utils.robot import Body, Footprint, Limits, RobotProfile
from dharma_utils.safety import box_distance

# The Lynx S10 of dharma_robots s10/robot.yaml: footprint with the wheels, the LiDAR guards and
# the U bars as body boxes, the limits and the creep of a turn in place
LIMITS = Limits(
    max_vx=1.5, max_vy=0.4, max_wz=1.0, max_accel=1.0, max_decel=0.5, max_yaw_accel=0.5,
    reaction_time=0.5, turn_drift=0.12, turn_front_clearance=0.12, turn_forward_left=0.10,
    turn_forward_right=0.12, turn_lateral_right=0.05, turn_settle_time=0.7,
)  # fmt: skip
BOXES = (
    0.44, 0.53, -0.07, 0.07, 0.395, 0.495,
    -0.53, -0.44, -0.07, 0.07, 0.395, 0.495,
    0.33, 0.40, -0.12, 0.12, 0.175, 0.265,
    -0.40, -0.33, -0.12, 0.12, 0.175, 0.265,
)  # fmt: skip
S10 = RobotProfile(
    footprint=Footprint(front=0.42, rear=0.42, half_width=0.23),
    body=Body(boxes=BOXES),
    limits=LIMITS,
)
HALF = S10.footprint.half_width
SECTORS = 360  # lidar_sector_node safety.num_sectors on the S10


def config(static=True, **shift) -> FollowerConfig:
    """path_follower_node as in s10/stack.yaml, with the static rule (or without)."""
    safety = SafetyConfig(
        lateral_margin=0.08, pass_margin=0.09, stop_margin=0.15, yaw_margin_deg=9.0,
        emergency_release_sec=0.5, check_measured=True, static_enabled=static,
        static_lateral_margin=0.06, static_pass_margin=0.07,
    )  # fmt: skip
    path_shift = PathShiftConfig(
        **{'clearance': 0.08, 'centre_room': 0.3, 'look_ahead': 3.0, 'emergency_slide': False,
           'static_clearance': 0.06, 'static_max_offset': 1.5, **shift}
    )  # fmt: skip
    return FollowerConfig(
        require_localization=False,
        speed=SpeedConfig(cruise=0.5),
        safety=safety,
        path_shift=path_shift,
        backtrack=BacktrackConfig(after_sec=5.0, speed=0.2),
    )


def rig_on(route_end: float, cfg: FollowerConfig) -> Rig:
    rig = Rig(route_of(straight_route(0.0, route_end)), cfg, robot=S10)
    rig.sectors = SECTORS
    return rig


def corridor(width: float, x0=3.0, x1=7.0, centre=0.0) -> np.ndarray:
    """Two walls width apart along the route from x0 to x1, 3 m deep (no way round)."""
    w = width / 2.0
    faces = [line(x0, x1, centre + w, 0.01), line(x0, x1, centre - w, 0.01)]
    ends = [np.column_stack((np.full(150, x), centre + np.r_[np.linspace(w, w + 3, 75),
                                                              np.linspace(-w - 3, -w, 75)]))
            for x in (x0, x1)]  # fmt: skip
    return np.vstack(faces + ends)


def drive(rig: Rig, seconds: float, until_x: float):
    """Run the rig; return (passed, the commands inside x 2.6-7.4, the poses)."""
    inside, poses = [], []
    for _ in range(round(seconds / rig.dt)):
        decision = rig.tick()
        poses.append(rig.pose)
        if 3.0 - 0.42 < rig.pose.x < 7.0 + 0.42 and decision.command is not None:
            inside.append(decision.command)
        if rig.pose.x > until_x:
            return True, inside, poses
    return False, inside, poses


def test_a_static_corridor_of_0_62_m_is_driven_in_its_middle_slowly():
    rig = rig_on(10.0, config())
    rig.static = corridor(0.62)
    assert rig.follower.start(rig.pose)[0]
    passed, inside, poses = drive(rig, 40.0, 8.0)
    assert passed
    lateral = [p.y for p in poses if 3.0 - 0.42 < p.x < 7.0 + 0.42]
    assert max(map(abs, lateral)) <= 0.005  # in the middle: 0.08 m from either wall
    speed = max(math.hypot(c.vx, c.vy) for c in inside)
    assert 0.25 < speed <= SafetyConfig().static_slow_speed + 1e-6


@pytest.mark.parametrize('centre', [0.03, -0.04])
def test_a_tight_corridor_off_the_route_is_driven_in_its_middle(centre):
    """0.62 m, its middle a few cm off the route: from afar it looks too narrow (sectors)."""
    rig = rig_on(10.0, config())
    rig.static = corridor(0.62, centre=centre)
    assert rig.follower.start(rig.pose)[0]
    passed, _, poses = drive(rig, 40.0, 8.0)
    assert passed
    lateral = [p.y - centre for p in poses if 3.0 - 0.42 < p.x < 7.0 + 0.42]
    assert max(map(abs, lateral)) <= 0.01


def test_the_same_corridor_is_refused_without_the_static_rule():
    rig = rig_on(10.0, config(static=False))
    rig.static = corridor(0.62)
    assert rig.follower.start(rig.pose)[0]
    passed, _, poses = drive(rig, 40.0, 8.0)
    assert not passed
    assert max(p.x for p in poses) + S10.footprint.front < 3.0  # never entered it


def test_without_safety_moving_it_drives_as_without_the_static_rule():
    """No perception/safety_moving with the scan: every obstacle moving, the same commands."""
    runs = []
    for static, moving_scan in ((False, True), (True, False)):
        rig = rig_on(10.0, config(static=static))
        rig.static = corridor(0.66)
        rig.obstacles = person(5.0, 1.5)
        rig.moving_scan = moving_scan
        assert rig.follower.start(rig.pose)[0]
        drive(rig, 20.0, 9.5)
        runs.append(rig.commands)
    assert runs[0] == runs[1]


def test_someone_standing_in_the_corridor_stops_the_robot():
    """Static walls 0.62 m apart, someone not known static in the corridor: it stops."""
    rig = rig_on(10.0, config())
    rig.static = corridor(0.62)
    rig.obstacles = person(5.5, 0.0, r=0.2)
    assert rig.follower.start(rig.pose)[0]
    passed, _, poses = drive(rig, 30.0, 8.0)
    assert not passed  # it waits (and backtrack backs it up now and then), never past
    gap = min(float(box_distance(S10.footprint, p.inverse().apply(rig.obstacles)).min())
              for p in poses)  # fmt: skip
    assert gap >= config().safety.stop_margin
    assert 'waiting for an obstacle' in ' '.join(d.report.message for d in rig.decisions)


def box_beside_the_lane() -> np.ndarray:
    """A box from the left into the lane up to 0.6 m right of the route: passed right, -0.96."""
    return block(5.0, 6.0, -0.6, 2.0, 0.02)


@pytest.mark.parametrize('static', [True, False])
def test_a_static_box_is_passed_beyond_max_offset_and_the_route_rejoined(static):
    """No search (search_offset = max_offset): only the static rule goes beyond 0.8 m."""
    rig = rig_on(14.0, config(static=static, search_offset=0.8))
    rig.static = box_beside_the_lane()
    assert rig.follower.start(rig.pose)[0]
    passed, _, poses = drive(rig, 45.0, 12.0)
    if not static:  # it waits before the box (never further than path shift goes)
        assert not passed and max(abs(p.y) for p in poses) <= 0.8 + 0.02
        return
    assert passed
    beside = [p.y for p in poses if 5.0 - 0.42 < p.x < 6.0 + 0.42]
    assert max(beside) < -0.9  # beyond max_offset, and no way back while the box is beside
    assert abs(poses[-1].y) < 0.03  # back on the route further along
    xs = [p.x for p in poses]
    assert all(b >= a - 0.02 for a, b in zip(xs, xs[1:]))  # never back to the blocked point
    gap = min(float(box_distance(S10.footprint, p.inverse().apply(rig.static)).min())
              for p in poses)  # fmt: skip
    assert gap >= 0.06


def test_a_box_not_known_static_gets_no_wide_shift():
    rig = rig_on(14.0, config(search_offset=0.8))
    rig.obstacles = box_beside_the_lane()
    assert rig.follower.start(rig.pose)[0]
    passed, _, poses = drive(rig, 20.0, 12.0)
    assert not passed and max(abs(p.y) for p in poses) <= 0.8 + 0.02


# path shift alone ----------------------------------------------------------------------------


def shifter(static=True, **cfg) -> PathShift:
    shift = config(**cfg).path_shift
    return PathShift(route_of(straight_route(0.0, 20.0)), S10, shift, static)


def test_a_lane_between_static_walls_keeps_the_static_clearance():
    """0.60 m: 0.07 m beside the body, the static clearance 0.06 fits, the moving 0.08 not."""
    walls = np.vstack((block(6.0, 10.0, 0.30, 2.5), block(6.0, 10.0, -2.5, -0.30)))
    out = shifter().update(5.0, 0.0, np.zeros((0, 2)), False, 0.0, 0.05, static=walls)
    assert out.clear and out.target == pytest.approx(0.0) and math.isinf(out.speed_limit)
    moving = shifter().update(5.0, 0.0, walls, False, 0.0, 0.05)  # the same walls, moving
    assert not moving.clear and moving.free_distance == pytest.approx(6.0 - 5.0 - 0.42)
    off = shifter(static=False).update(5.0, 0.0, np.zeros((0, 2)), False, 0.0, 0.05, static=walls)
    assert off == moving  # the rule off: static points count as moving ones


def test_with_no_clear_offset_the_middle_of_a_lane_that_looks_too_narrow_is_the_target():
    """Walls 3 cm off the route that look nearer further ahead, as sector points do."""
    s, depth = np.meshgrid(np.linspace(6.0, 10.0, 81), np.linspace(0.0, 2.5, 51))
    s, depth = s.ravel(), depth.ravel()  # 2.5 m deep: no way round
    walls = np.vstack([np.column_stack((s, 0.03 + side * (0.32 - 0.01 * (s - 6.0) + depth)))
                       for side in (1.0, -1.0)])  # fmt: skip
    shift = shifter(static=False)
    out = shift.update(5.0, 0.0, walls, False, 0.0, 0.05)
    assert not out.clear and out.target == pytest.approx(0.03)  # 0 and 0.1: walls sooner
    fresh = shifter(static=False)
    s_pts, d_pts = fresh.corridor.coordinates(5.0, walls)
    assert fresh.choose(s_pts, d_pts, 5.0, 0.0)[0] == 0.0  # without the middle: the route


def test_only_static_obstacles_widen_the_offsets_and_at_once():
    box = block(5.8, 6.8, -0.6, 2.0)
    shift = shifter(search_offset=0.8)
    out = shift.update(5.0, 0.0, np.zeros((0, 2)), False, 0.0, 0.05, static=box)
    assert out.clear and out.wide and -1.5 - 1e-9 <= out.target < -0.8
    out = shifter(search_offset=0.8).update(5.0, 0.0, box, False, 0.0, 0.05)
    assert not out.clear and not out.wide and abs(out.target) <= 0.8 + 1e-9


def test_people_across_the_lane_beside_a_static_box_get_no_wide_shift():
    """Moving obstacles that alone leave no clear offset: wait for them as before."""
    people = np.vstack([person(6.3, y, r=0.25) for y in np.arange(-0.6, -1.81, -0.4)])
    shift = shifter(search_offset=0.8)
    out = shift.update(5.0, 0.0, people, False, 0.0, 0.05, static=block(5.8, 6.8, -0.4, 2.0))
    assert not out.wide and abs(out.target) <= 0.8 + 1e-9


def test_the_wide_shift_ends_back_on_the_route():
    shift = shifter(search_offset=0.8)
    box = block(5.8, 6.8, -0.6, 2.0)
    out = shift.update(5.0, 0.0, np.zeros((0, 2)), False, 0.0, 0.05, static=box)
    lateral, t = out.target, 0.05
    shift.offset = lateral
    for _ in range(200):  # past it, nothing around: back onto the route
        out = shift.update(9.0, lateral, np.zeros((0, 2)), False, t, 0.05)
        lateral, t = out.offset, t + 0.05
    assert out.target == 0.0 and not out.wide and abs(out.offset) < 0.03


def test_a_detour_runs_as_far_as_static_max_offset_with_static_obstacles_in_view():
    rig = rig_on(10.0, config(search_offset=1.0, static_max_offset=1.8))
    follower = rig.follower
    assert follower._detour_limit(None) == pytest.approx(1.0)
    assert follower._detour_limit(np.array([[1.0, 0.0]])) == pytest.approx(1.8)
