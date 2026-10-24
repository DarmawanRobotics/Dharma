"""Path shift: corridor in route coordinates, offset choice, return delay, speed limits."""

from __future__ import annotations

import math

import numpy as np
import pytest
from sim import OUT_AND_BACK, route_of, straight_route

from dharma_navigation.core.config.follower import PathShiftConfig
from dharma_navigation.core.shift.path_shift import PathShift
from dharma_utils.robot import Footprint, Limits, RobotProfile
from dharma_utils.safety import stopping_speed

ROBOT = RobotProfile(
    footprint=Footprint(front=0.40, rear=0.40, half_width=0.28),
    limits=Limits(max_decel=0.5, reaction_time=0.0),
)
CONFIG = PathShiftConfig()


def shifter(config=CONFIG, route=None):
    return PathShift(route or route_of(straight_route(0.0, 20.0)), ROBOT, config)


def person(x, y, r=0.25, n=12):
    """Points on the outline of someone standing at x, y."""
    return np.array([(x + r * math.cos(a), y + r * math.sin(a)) for a in np.linspace(0, 6.3, n)])


def choose(points, current=0.0, s_robot=5.0, config=CONFIG):
    shift = shifter(config)
    shift.target = current
    s_pts, d_pts = shift.corridor.coordinates(s_robot, np.asarray(points, float))
    return shift, shift.choose(s_pts, d_pts, s_robot)


def test_clear_route_keeps_the_offset_at_zero():
    _, (offset, free, clear) = choose([(8.0, 2.5), (11.0, -2.0)])
    assert clear and offset == 0.0 and math.isinf(free)


def test_person_on_the_route_is_passed_with_clearance():
    _, (offset, _, clear) = choose(person(7.0, 0.0))
    assert clear and 0.25 + 0.28 + 0.10 <= abs(offset) <= 0.8 + 1e-9


def test_keeps_its_side_and_returns_only_when_past():
    _, keep = choose(person(7.0, 0.0), current=0.7)
    assert keep[0] == pytest.approx(0.7)
    _, beside = choose(person(5.0, 0.0), current=0.7)
    assert beside[0] == pytest.approx(0.7)
    _, behind = choose(person(3.8, 0.0), current=0.7)
    assert behind[0] == 0.0


def test_no_gap_slows_to_a_stop_with_the_stopping_model():
    """N3: the limit is dharma_utils.safety.stopping_speed of the free distance."""
    wall = np.vstack([person(7.0, y) for y in np.arange(-1.4, 1.5, 0.4)])
    shift, (_, free, clear) = choose(wall)
    assert not clear
    limit = shift.speed_limit(free)
    assert limit == pytest.approx(stopping_speed(free - CONFIG.stop_margin, 0.5, 0.0))
    _, (_, close, _) = choose(wall, s_robot=6.2)
    assert shift.speed_limit(close) == 0.0


def test_return_waits_for_the_delay():
    shift = shifter()
    out = shift.update(5.0, 0.0, person(7.0, 0.0), False, 0.0, 0.05)
    side = out.target
    assert side != 0.0
    shift.offset = side
    assert shift.update(5.0, side, np.zeros((0, 2)), False, 1.0, 0.05).target == side
    assert shift.update(5.0, side, np.zeros((0, 2)), False, 1.6, 0.05).target == 0.0


def test_blind_scan_stops():
    """F1: a scan with blocked sectors gives speed limit 0, never a clear corridor."""
    out = shifter().update(5.0, 0.0, np.zeros((0, 2)), True, 0.0, 0.05)
    assert out.blind and out.speed_limit == 0.0 and not out.clear


def test_measured_offset_limits_the_speed():
    """F4: commanded offset clear but the robot is still beside the obstacle line: slow."""
    shift = shifter()
    shift.target = shift.offset = 0.7
    obstacle = person(6.2, 0.0)
    lagging = shift.update(5.0, 0.0, obstacle, False, 0.0, 0.05)
    there = shifter()
    there.target = there.offset = 0.7
    arrived = there.update(5.0, 0.7, obstacle, False, 0.0, 0.05)
    assert lagging.speed_limit < 0.45 and math.isinf(arrived.speed_limit)


def test_offset_never_exceeds_max_offset():
    box = [(7.0, y) for y in np.arange(-0.7, 0.71, 0.05)]
    _, (_, _, clear) = choose(box)
    assert not clear


def test_wall_behind_the_start_and_beyond_the_end_are_ignored():
    shift = shifter(route=route_of(straight_route(0.0, 10.0)))
    wall = np.array([(-1.5, y) for y in np.arange(-1.5, 1.51, 0.1)])
    s_pts, d_pts = shift.corridor.coordinates(0.0, wall)
    assert shift.choose(s_pts, d_pts, 0.0) == (0.0, math.inf, True)
    s_pts, d_pts = shift.corridor.coordinates(9.0, person(11.0, 0.0))
    assert shift.choose(s_pts, d_pts, 9.0)[0] == 0.0


def test_the_return_leg_is_not_in_the_way():
    """F5: on an out-and-back route the parallel return leg (0.8 m away) is the route too."""
    shift = shifter(route=route_of(OUT_AND_BACK))
    s_pts, d_pts = shift.corridor.coordinates(4.0, person(6.0, 0.8))
    offset, _, clear = shift.choose(s_pts, d_pts, 4.0)
    assert clear and offset == 0.0


def test_committed_offset_waits_for_a_held_robot():
    """E4 seed 16: a held robot's offset never runs off toward a target on the other side."""
    shift = shifter()
    shift.target = shift.offset = 0.7
    crossing = person(6.5, 0.4)
    for i in range(200):
        out = shift.update(5.0, 0.7, crossing, False, 0.05 * i, 0.05)
    assert out.target < 0.0
    assert abs(0.7 - out.offset) <= CONFIG.max_lead + 1e-9


def test_committed_offset_follows_the_robot():
    shift = shifter()
    lateral = 0.0
    for i in range(100):
        out = shift.update(5.0, lateral, person(7.5, 0.0), False, 0.05 * i, 0.05)
        assert abs(out.offset - lateral) <= CONFIG.max_lead + 1e-9
        lateral += 0.5 * (out.offset - lateral)
    assert out.offset == pytest.approx(out.target)


def test_held_forward_still_slides_toward_the_offset():
    """E4 seeds 3, 7: speed 0 ahead (within stop_margin) keeps the sideways slide."""
    shift = shifter()
    for i in range(5):
        out = shift.update(5.0, 0.0, person(6.0, 0.0), False, 0.05 * i, 0.05)
    assert out.speed_limit == 0.0 and out.target != 0.0
    assert out.slide * out.target > 0.0


def test_no_return_through_a_person_beside():
    """E4 seed 3: the scan sees only the near side of a person beside the robot; the way back
    toward the route crosses that person, so the offset stays on the robot's side."""
    a = np.linspace(-math.pi, 0.0, 9)
    near_side = np.column_stack((6.35 + 0.25 * np.cos(a), -0.03 + 0.25 * np.sin(a)))
    shift = shifter()
    shift.target = shift.offset = -0.8
    s_pts, d_pts = shift.corridor.coordinates(6.62, near_side)
    offset, _, clear = shift.choose(s_pts, d_pts, 6.62, lateral=-0.77)
    assert clear and offset <= -0.6


def corner_route():
    """East along y = 0 to a corner at (4.7, 0), then north."""
    east = straight_route(0.0, 4.7)
    north = [(4.7, y) for y in np.arange(0.1, 3.0, 0.1)]
    return route_of(east + north)


def test_points_beyond_an_outer_corner_keep_their_distance():
    """Open item: a wall 0.8 m beyond a corner was projected onto it (d = -0.3 m at s = 4.7)."""
    shift = shifter(route=corner_route())
    wall = np.array([(5.5, y) for y in np.arange(-1.5, 1.51, 0.05)])
    s_pts, d_pts = shift.corridor.coordinates(3.9, wall)
    corner = np.abs(s_pts - 4.7) < 1e-6
    assert corner.any()
    assert np.all(np.abs(d_pts[corner]) >= 0.8 - 1e-6)
    assert np.all(d_pts[corner] < 0.0)  # the outer side of a left turn is on the right
    out = shift.update(3.9, 0.0, wall, False, 0.0, 0.05, hold=True)
    assert math.isinf(out.free_distance)


def test_a_point_at_the_outer_corner_still_blocks():
    shift = shifter(route=corner_route())
    s_pts, d_pts = shift.corridor.coordinates(3.9, np.array([[4.9, -0.1]]))
    assert s_pts == pytest.approx([4.7]) and d_pts == pytest.approx([-math.hypot(0.2, 0.1)])
    out = shift.update(3.9, 0.0, np.array([[4.9, -0.1]]), False, 0.0, 0.05, hold=True)
    assert out.free_distance == pytest.approx(4.7 - 3.9 - 0.4)
