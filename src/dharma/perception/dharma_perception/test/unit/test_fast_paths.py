"""The per-cloud fast paths give what the plain per-point computations gave."""

from __future__ import annotations

import math

import numpy as np
import pytest

from dharma_perception.core.blindness import _region
from dharma_perception.core.floor import fit_floor
from dharma_perception.core.grid import VisibilityGrid
from dharma_perception.core.sectors import SectorLayout
from dharma_perception.core.unseen import UnseenRays, unseen_ranges
from dharma_utils.math import Pose2D, default_rng
from dharma_utils.robot import Footprint

FOOT = Footprint(front=0.4, rear=0.4, half_width=0.25)


def insert_per_point(grid, odom_base, stamp, base, z):
    """The grid insert as it was: every point through np.minimum.at and np.maximum.at."""
    odom = odom_base.apply(base)
    idx = np.floor((odom - grid.origin) / grid.resolution).astype(np.int64)
    inside = np.all((idx >= 0) & (idx < grid.n), axis=1)
    order = np.argsort(np.einsum('ij,ij->i', base, base)[inside], kind='stable')
    rows, cols = idx[inside][order, 1], idx[inside][order, 0]
    odom, z = odom[inside][order], z[inside][order]
    fresh = ~np.isfinite(grid.obstacle_at[rows, cols])
    grid.low[rows[fresh], cols[fresh]] = math.inf
    grid.high[rows[fresh], cols[fresh]] = -math.inf
    np.minimum.at(grid.low, (rows, cols), z)
    np.maximum.at(grid.high, (rows, cols), z)
    _, first = np.unique(rows * grid.n + cols, return_index=True)
    grid.point[rows[first], cols[first]] = odom[first]
    grid.obstacle_at[rows, cols] = stamp


def test_the_grid_insert_per_cell_keeps_what_the_per_point_insert_kept():
    rng = default_rng(3)
    fast, slow = VisibilityGrid(3.0, 0.05, 10.0, 5.0), VisibilityGrid(3.0, 0.05, 10.0, 5.0)
    for step in range(4):
        pose = Pose2D(0.07 * step, 0.02 * step, 0.1 * step)
        base = np.round(rng.uniform(-2.0, 2.0, (6000, 2)), 2)  # many ties in distance
        z = np.round(rng.uniform(0.05, 1.0, len(base)), 2)
        for grid in (fast, slow):
            grid.update(pose, 0.1 * step, lambda xy: xy[:, 0] > 1.0, np.empty((0, 2)))
        fast._insert(pose, 0.1 * step, base, z)
        insert_per_point(slow, pose, 0.1 * step, base, z)
        kept = np.isfinite(slow.obstacle_at)
        assert np.array_equal(np.isfinite(fast.obstacle_at), kept)
        for name in ('obstacle_at', 'low', 'high', 'point'):
            assert np.array_equal(getattr(fast, name)[kept], getattr(slow, name)[kept]), name


def test_the_quarters_by_sign_are_the_quarters_by_angle():
    rng = default_rng(5)
    x = np.r_[rng.normal(size=5000), 0.0, 0.0, -1.0, 1.0, 0.0, -0.0, -1.0, 2.0]
    y = np.r_[rng.normal(size=5000), 0.0, 1.0, 0.0, 0.0, -1.0, 1.0, -0.0, -0.0]
    azimuth = np.mod(np.arctan2(y, x) + math.pi, 2.0 * math.pi)
    by_angle = np.minimum((azimuth / (math.pi / 2.0)).astype(np.int64), 3)
    assert np.array_equal(_region(x, y, 4), by_angle)


def test_unseen_rays_cache_what_no_head_sees_and_ask_the_grid_within_its_reach():
    layout = SectorLayout.circle(72, 0.1, 4.0)
    rays = UnseenRays(layout, FOOT, 0.05)

    def seen(xy):
        return np.abs(xy[:, 1]) > 0.3

    def recent(xy):
        return np.hypot(xy[:, 0], xy[:, 1]) < 1.0

    def known_free(xy):
        return seen(xy) | recent(xy)

    plain = unseen_ranges(layout, known_free, FOOT, 0.05)
    assert np.array_equal(rays.ranges(seen, 'live', recent, 1.5), plain)
    assert np.array_equal(rays.ranges(seen, 'live', recent, 1.5), plain)  # cached
    # nothing beyond the grid's reach is asked: recent space there counts as unseen
    assert not np.array_equal(rays.ranges(seen, 'live', recent, 0.5), plain)
    nothing = unseen_ranges(layout, seen, FOOT, 0.05)
    assert np.array_equal(rays.ranges(seen, 'live', recent, 0.0), nothing)


def test_a_dense_floor_is_fitted_on_a_part_as_on_all_of_it():
    rng = default_rng(7)
    xy = rng.uniform(-1.5, 1.5, (60000, 2))
    floor = 0.01 * xy[:, 0] - 0.02 * xy[:, 1] + 0.015 + rng.normal(0.0, 0.01, len(xy))
    walls = rng.uniform(0.3, 1.5, 20000)
    height = np.r_[floor, walls]
    fitted = fit_floor(np.vstack((xy, xy[:20000])), height, 0.2, 0.08)
    assert fitted.fitted
    assert (fitted.a, fitted.b, fitted.c) == pytest.approx((0.01, -0.02, 0.015), abs=1e-3)


def test_a_few_floor_points_among_many_count_as_all_of_them():
    rng = default_rng(9)
    xy = rng.uniform(-1.5, 1.5, (40000, 2))
    height = rng.uniform(0.3, 1.5, len(xy))
    height[:400] = 0.0  # 400 floor points among 40k: every 5th fitted, 80 seen, 400 counted
    assert fit_floor(xy, height, 0.2, 0.08).fitted
    height[:400:4] = 0.9  # 300 floor points left: a fit too
    assert fit_floor(xy, height, 0.2, 0.08).fitted
    height[:400] = 0.9
    height[:50] = 0.0  # 50: too few
    assert not fit_floor(xy, height, 0.2, 0.08).fitted
