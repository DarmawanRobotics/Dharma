"""side_camera.*: which camera points are obstacles, and merge_points into a sector scan."""

from __future__ import annotations

from dataclasses import replace
import math

import numpy as np
import pytest
from two_heads import ROBOT

from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.sectors import BLOCKED, SectorLayout, kth_ranges
from dharma_perception.core.side_camera import BesideBody, merge_points
from dharma_utils.math import default_rng

CIRCLE = SectorLayout.circle(72, 0.1, 4.0)
FRONT = SectorLayout.front(math.pi, 32, 0.1, 8.0)


def merge(layout: SectorLayout, ranges, xy) -> np.ndarray:
    return merge_points(ranges, layout.angle_min, layout.increment, np.asarray(xy, float))


def at(layout: SectorLayout, deg: float) -> int:
    rel = (math.radians(deg) - layout.angle_min) % (2.0 * math.pi)
    return int(rel // layout.increment)


def test_off_by_default():
    c = PerceptionConfig().side_camera
    assert not c.enabled
    assert (c.topic, c.max_age, c.max_distance) == ('/side_camera/obstacles', 0.6, 0.3)


def test_a_point_beside_the_body_is_the_range_of_its_sector():
    out = merge(CIRCLE, CIRCLE.free(), [[0.0, 0.33]])
    assert out.dtype == np.float32
    assert out[at(CIRCLE, 90.0)] == pytest.approx(0.33)
    assert np.count_nonzero(out < CIRCLE.range_max) == 1


def test_the_nearer_wins_and_a_lidar_obstacle_is_never_cleared():
    lidar = CIRCLE.free()
    lidar[at(CIRCLE, 90.0)] = 0.30  # the LiDAR (or its memory) is nearer
    lidar[at(CIRCLE, -90.0)] = 0.50
    out = merge(CIRCLE, lidar, [[0.0, 0.33], [0.0, -0.40], [0.0, -0.45]])
    assert out[at(CIRCLE, 90.0)] == pytest.approx(0.30)
    assert out[at(CIRCLE, -90.0)] == pytest.approx(0.40)
    assert np.all(out <= lidar)
    assert lidar[at(CIRCLE, -90.0)] == pytest.approx(0.50)  # the input is not changed


def test_blocked_sectors_stay_blocked():
    scan = CIRCLE.free()
    scan[at(CIRCLE, 90.0)] = BLOCKED
    out = merge(CIRCLE, scan, [[0.0, 0.33]])
    assert out[at(CIRCLE, 90.0)] == BLOCKED
    assert np.all(merge(CIRCLE, CIRCLE.blocked(), [[0.0, 0.33], [0.3, 0.3]]) == BLOCKED)


def test_the_same_sectors_as_the_scan():
    rng = default_rng(3)
    a, r = rng.uniform(-math.pi, math.pi, 500), rng.uniform(0.2, 3.5, 500)
    xy = np.column_stack((r * np.cos(a), r * np.sin(a)))
    for layout in (CIRCLE, FRONT):
        np.testing.assert_array_equal(merge(layout, layout.free(), xy), kth_ranges(layout, xy, 1))


def test_a_narrower_scan_leaves_the_points_outside_it_out():
    out = merge(FRONT, FRONT.free(), [[-0.5, 0.01], [0.0, -0.33]])
    assert out[at(FRONT, -90.0)] == pytest.approx(0.33)
    assert np.count_nonzero(out < FRONT.range_max) == 1  # behind: not in the front scan


def test_float32_message_fields_still_cover_the_whole_circle():
    angle_min, inc = np.float32(CIRCLE.angle_min), np.float32(CIRCLE.increment)
    just_short = [[math.cos(math.pi - 1e-6), math.sin(math.pi - 1e-6)]]
    out = merge_points(CIRCLE.free(), float(angle_min), float(inc), just_short)
    assert out[-1] == pytest.approx(1.0)


def test_nothing_or_garbage_changes_nothing():
    np.testing.assert_array_equal(merge(CIRCLE, CIRCLE.free(), np.empty((0, 2))), CIRCLE.free())
    np.testing.assert_array_equal(
        merge(CIRCLE, CIRCLE.free(), [[math.nan, 0.3], [math.inf, 0.0]]), CIRCLE.free()
    )
    assert np.all(merge_points(CIRCLE.free(), 0.0, 0.0, [[0.0, 0.33]]) == CIRCLE.range_max)


def beside(max_distance: float = 0.3) -> BesideBody:
    config = PerceptionConfig()
    config = replace(config, side_camera=replace(config.side_camera, max_distance=max_distance))
    return BesideBody.of(config, ROBOT)


def test_points_near_the_body_are_obstacles_off_the_robot_and_far_ones_not():
    # the two heads' robot: footprint 0.42 / 0.42 / 0.23, self-filter bands 0.05 (side 0.28)
    xy = np.array([
        [0.0, 0.33],  # 0.10 m off the side: 0.05 m from the banded body
        [0.0, -0.57],  # 0.29 m from the banded body
        [0.0, 0.25],  # in the self-filter band: possibly touching
        [0.0, 0.60],  # 0.32 m from the banded body: farther than max_distance
        [0.0, 0.10],  # on the robot
        [0.50, 0.0],  # on the guard bar
        [math.nan, 0.3],
    ])  # fmt: skip
    kept = beside().select(xy)
    assert kept.tolist() == [[0.0, 0.33], [0.0, -0.57], [0.0, 0.25]]
    assert beside(0.5).select(xy).tolist() == [[0.0, 0.33], [0.0, -0.57], [0.0, 0.25], [0.0, 0.6]]


def test_camera_points_join_safety_moving_too():
    # the mux reads an obstacle in safety_scan that safety_moving lacks as static (passed
    # closely): a camera point must be in both, never static
    import time
    from types import SimpleNamespace

    from dharma_perception.core.pipeline import ScanResult
    from dharma_perception.utils.side_camera import SideCamera

    camera = object.__new__(SideCamera)
    camera.beside = beside()
    camera.config = SimpleNamespace(max_age=0.6)
    camera._got = (np.array([[0.0, 0.33]]), time.monotonic())
    far = np.full(CIRCLE.num_sectors, 4.0, dtype=np.float32)
    result = ScanResult(front=far.copy(), safety=far.copy(), obstacles=None, moving=far.copy())
    merged = camera.merged(result, CIRCLE)
    i = at(CIRCLE, 90.0)
    assert merged.safety[i] == pytest.approx(0.33, abs=1e-3)
    assert merged.moving[i] == merged.safety[i]
    assert camera.merged(replace(result, moving=None), CIRCLE).moving is None  # moving.* off
