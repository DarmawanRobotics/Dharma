"""The visibility grid across blocked clouds and gaps; the body edge; 2D input; the floor fit."""

from __future__ import annotations

from dataclasses import replace
import math

import numpy as np
import pytest
from test_unseen_pipeline import frame, ready, sector
from two_heads import room

from dharma_perception.core.config import FilterConfig
from dharma_perception.core.filtering import Obstacles, band_points
from dharma_perception.core.sectors import SectorLayout
from dharma_perception.core.stage import Filtered
from dharma_perception.core.unseen import unseen_ranges
from dharma_utils.math import Pose2D

BOX = np.array([[0.6, 0.5, -0.1]] * 6)


def passed_box(pipeline, stamp=1.0):
    """Drive 0.5 m past a box: it ends up beside the body, in the slab no head sees."""
    pipeline.process(frame(np.vstack((room(), BOX)), Pose2D(), 0.0))
    return pipeline.process(frame(room(), Pose2D(0.5, 0.0, 0.0), stamp))


def test_a_blocked_cloud_keeps_the_obstacle_beside_the_body():
    pipeline = ready()
    assert passed_box(pipeline).safety[sector(79)] < 0.6
    blocked = pipeline.blocked('no TF base <- lidar')
    assert blocked.safety.max() == 0.0 and blocked.unseen.max() == 0.0
    result = pipeline.process(frame(room(), Pose2D(0.5, 0.0, 0.0), 1.2))
    assert result.safety[sector(79)] < 0.6  # still an obstacle, not only unseen


def test_a_gap_longer_than_memory_sec_forgets():
    pipeline = ready(memory_sec=5.0)
    passed_box(pipeline)
    result = pipeline.process(frame(room(), Pose2D(0.5, 0.0, 0.0), 7.0))
    assert result.safety[sector(79)] > 2.5


def test_lost_odometry_forgets():
    pipeline = ready()
    passed_box(pipeline)
    assert pipeline.process(frame(room(), None, 1.1)).safety[sector(79)] > 2.5


def test_unseen_space_beside_the_guard_starts_off_the_body_not_the_reach_box():
    seeing = ready().seeing
    assert seeing.on_robot(np.array([[0.48, 0.0], [0.5, 0.15], [0.3, 0.27]])).tolist() == [
        True,
        False,
        True,  # the side band
    ]
    layout = SectorLayout.circle(72, 0.1, 4.0)

    def shadow(xy):  # the guard's shadow: nothing seen 0.45-0.56 m ahead
        return ~((xy[:, 0] > 0.45) & (xy[:, 0] < 0.56))

    ranges = unseen_ranges(layout, shadow, seeing.on_robot, 0.05)
    assert ranges[sector(17)] == pytest.approx(0.5, abs=0.03)  # (0.48, 0.15): free space


def test_a_scan_without_off_body_points_takes_every_head_as_live():
    pipeline = ready()
    cloud = Filtered(Obstacles.empty(), 0.0, Pose2D(), None)
    kept, unseen = pipeline.seeing.step(cloud, Obstacles.empty())
    assert pipeline.seeing.live == (True, True) and len(kept) == 0
    assert unseen[sector(0)] == pytest.approx(4.0) and unseen[sector(90)] < 0.35


def test_a_rejected_floor_fit_keeps_height_min_and_says_why():
    config = replace(FilterConfig(), floor_fit=True, near_height_min=0.02)
    feet = np.array([[0.5, 0.0, -0.25]] * 5)  # 0.04 m above the floor, too few floor points
    _, height, keep, floor = band_points(feet, 0.29, config, None)
    assert floor is not None and not floor.fitted and 'floor points' in floor.note
    assert not keep.any() and height[0] == pytest.approx(0.04)
    # the same floor is reused for the band returns (no second fit on a few points)
    _, _, keep, again = band_points(feet, 0.29, config, None, floor)
    assert again is floor and not keep.any()


def test_a_fitted_floor_is_shared_with_the_band_returns():
    config = replace(FilterConfig(), floor_fit=True, near_height_min=0.02)
    xs, ys = np.meshgrid(np.linspace(-1.2, 1.2, 30), np.linspace(-1.2, 1.2, 30))
    ground = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, -0.32)))  # 3 cm low
    _, _, _, floor = band_points(ground, 0.29, config, None)
    assert floor.fitted and floor.c == pytest.approx(-0.03, abs=1e-6)
    foot = np.array([[0.05, 0.27, -0.27]])  # in the side band, 5 cm above the real floor
    _, _, keep, _ = band_points(foot, 0.29, config, None, floor)
    assert keep.tolist() == [True]
    assert not math.isnan(float(floor.c))
