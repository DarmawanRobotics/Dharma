"""Point selection and velocity limits (no NeuPAN needed)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from dharma_neupan.geometry import (
    body_distance,
    body_vertices,
    choose_lane,
    free_lanes,
    limit_route,
    limit_velocity,
    plan_at,
    reachable,
    select_points,
    to_body,
    to_world,
)

BODY = (0.42, 0.42, 0.23)


def test_body_distance():
    points = np.array([[0.0, 0.0], [1.42, 0.0], [0.0, -0.53], [0.52, 0.33], [-0.5, 0.0]])
    assert np.allclose(body_distance(points, *BODY), [0.0, 1.0, 0.3, math.hypot(0.1, 0.1), 0.08])


def test_vertices_ccw_like_neupan():
    v = body_vertices(*BODY)
    assert v.shape == (2, 4)
    assert np.allclose(v[:, 0], [-0.42, -0.23]) and np.allclose(v[:, 2], [0.42, 0.23])


def test_select_keeps_the_nearest_one_per_cell_in_range():
    points = np.array(
        [[0.0, 0.0], [0.5, 0.0], [0.51, 0.001], [3.0, 0.0], [9.0, 0.0], [np.nan, 1.0], [0.0, 0.4]]
    )
    chosen = select_points(points, 5.0, 0.05, 10, BODY)
    assert chosen.tolist() == [[0.5, 0.0], [0.0, 0.4], [3.0, 0.0]]
    assert select_points(points, 5.0, 0.05, 1, BODY).tolist() == [[0.5, 0.0]]
    assert select_points(np.zeros((0, 2)), 5.0, 0.05, 10, BODY).shape == (0, 2)


def test_frames():
    world = to_world(np.array([[1.0, 0.0]]), 2.0, 3.0, math.pi / 2)
    assert np.allclose(world, [[2.0, 4.0]])
    assert np.allclose(to_body(0.0, 1.0, math.pi / 2), (1.0, 0.0))


def test_limit_keeps_the_direction():
    vx, vy = limit_velocity(0.3, 0.6, 1.0, 0.4, 1.0)
    assert math.isclose(vy, 0.4) and math.isclose(vx, 0.2)
    vx, vy = limit_velocity(0.6, 0.0, 1.0, 0.4, 0.4)
    assert math.isclose(vx, 0.4) and vy == 0.0


def test_a_lane_beside_a_box_is_free_and_reachable():
    beside = np.array([-0.6, -0.2, -0.3, 0.6])  # the walls of a 1.2 m corridor, a box
    free = free_lanes(beside, 0.23, 0.05, 0.5)
    assert np.allclose(free, [0.1, 0.15, 0.2, 0.25, 0.3])  # 0.28 from a point at least
    assert choose_lane(free, previous=0.0, here=0.0) == pytest.approx(0.1)
    assert choose_lane(free, previous=0.25, here=0.1) == 0.25  # keeps its lane
    wall = np.array([0.6])
    assert np.allclose(reachable(np.array([0.2, 0.9]), 0.0, wall, 0.23, 0.0), [0.2])
    assert choose_lane(np.array([]), 0.0, 0.0) is None


def test_the_plan_at_a_time_and_the_cap_along_the_route():
    plan = np.array([[0.0, 0.0], [0.1, 0.0], [0.3, 0.1]])  # 0.1 s apart
    velocity, position = plan_at(plan, 0.1, 0.15)
    assert velocity == pytest.approx([2.0, 1.0]) and position == pytest.approx([0.2, 0.05])
    velocity, position = plan_at(plan, 0.1, 0.3)  # past its end: on with the last step
    assert velocity == pytest.approx([2.0, 1.0]) and position == pytest.approx([0.5, 0.2])
    assert plan_at(plan, 0.1, 0.0)[0] == pytest.approx([1.0, 0.0])
    inf = math.inf
    assert limit_route(0.8, 0.4, 0.0, 0.4, inf) == pytest.approx((0.4, 0.2)), 'direction kept'
    assert limit_route(0.2, 0.4, 0.0, 0.4, inf) == pytest.approx((0.2, 0.4))
    assert limit_route(-0.2, 0.1, 0.0, 0.4, inf) == pytest.approx((-0.2, 0.1))
    assert limit_route(0.0, 0.8, math.pi / 2, 0.4, inf) == pytest.approx((0.0, 0.4))
    # across on its own, the part along kept: the S10's swerve at 0.8 m/s cruise (max_vy 0.4)
    assert limit_route(0.62, 0.66, 0.0, 0.8, 0.4) == pytest.approx((0.62, 0.4))
    assert limit_route(0.66, -0.62, math.pi / 2, 0.8, 0.4) == pytest.approx((0.4, -0.62))
    assert limit_route(1.0, 1.0, 0.0, 0.5, 0.4) == pytest.approx((0.5, 0.4))


def test_yield_backs_straight_away_from_the_nearest_point():
    """Within NeuPAN's collision_threshold the robot backs away from whoever is at the body."""
    import math

    from dharma_neupan.controller import YIELD_SPEED, yield_velocity

    vx, vy = yield_velocity((0.6, 0.0), 0.0, 0.25)  # someone ahead: straight back
    assert vx == pytest.approx(-YIELD_SPEED) and vy == pytest.approx(0.0)
    vx, vy = yield_velocity((0.6, 0.0), math.pi / 2, 0.25)  # facing +y: back along -y
    assert vx == pytest.approx(0.0, abs=1e-9) and vy == pytest.approx(-YIELD_SPEED)
    assert yield_velocity((0.6, 0.0), 0.0, 0.0) == (0.0, 0.0)  # reversing off: hold
