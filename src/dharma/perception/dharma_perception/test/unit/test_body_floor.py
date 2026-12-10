"""Self filter per edge and by body part; heights above a fitted floor near the robot."""

from __future__ import annotations

import numpy as np
from two_heads import ROBOT

from dharma_perception.core.config import FilterConfig
from dharma_perception.core.filtering import band_mask, in_band, obstacle_points, robot_mask
from dharma_utils.math import default_rng
from dharma_utils.robot import Footprint, RobotProfile

FOOT = Footprint(front=0.4, rear=0.4, half_width=0.28)


def test_self_filter_bands_per_edge():
    """A wide band ahead (a LiDAR guard) need not hide what a sideways motion runs into."""
    points = np.array([[0.47, 0.0, 0.0], [0.0, 0.33, 0.0], [-0.47, 0.0, 0.0]])
    same = FilterConfig(self_margin=0.10)  # side and rear follow self_margin
    assert same.side_margin == same.rear_margin == 0.10
    robot = RobotProfile(footprint=FOOT)
    assert robot_mask(points, robot, same).tolist() == [True, True, True]
    narrow = FilterConfig(self_margin=0.10, self_margin_side=0.03, self_margin_rear=0.05)
    assert robot_mask(points, robot, narrow).tolist() == [True, False, False]
    kept = obstacle_points(points, FOOT, 0.0, FilterConfig(height_min=-1.0, **_bands()), None)
    assert sorted(np.round(kept.xy[:, 1], 2).tolist()) == [0.0, 0.33]  # beside and behind


def _bands():
    return {'self_margin': 0.10, 'self_margin_side': 0.03, 'self_margin_rear': 0.05}


def test_a_body_part_is_the_robot_without_a_wide_band():
    """The guard box masks the guard's returns; a box beside it 5 cm lower is an obstacle."""
    narrow = FilterConfig(self_margin=0.02)
    guard, under = [0.5, 0.0, 0.07], [0.5, 0.0, -0.05]  # base_link z; 0.36 / 0.24 m up
    points = np.array([guard, under, [0.43, 0.15, 0.0]])
    assert robot_mask(points, ROBOT, narrow).tolist() == [True, False, True]
    assert band_mask(points, ROBOT).tolist() == [False, True, True]  # the part is not the band


def floor_with_bowl(offset: float = 0.03) -> np.ndarray:
    """A floor `offset` m above the nominal one within 1.5 m (level base frame, heights)."""
    rng = default_rng(5)
    xy = rng.uniform(-1.4, 1.4, (4000, 2))
    xy = xy[np.hypot(xy[:, 0], xy[:, 1]) > 0.5]
    return np.column_stack((xy, rng.normal(offset, 0.008, len(xy)) - 0.29))


def test_a_fitted_floor_shows_feet_near_the_robot():
    """A 7 cm foot on a floor 3 cm high: under height_min 0.12 nominal, seen above the fit."""
    foot = np.array([[0.8, 0.0, 0.03 + 0.07 - 0.29]] * 3)
    points = np.vstack((floor_with_bowl(), foot))
    nominal = FilterConfig(height_min=0.12)
    _, _, keep = in_band(points, 0.29, nominal, None)
    assert not keep[-3:].any()
    fitted = FilterConfig(height_min=0.12, floor_fit=True, near_height_min=0.05)
    _, height, keep = in_band(points, 0.29, fitted, None)
    assert keep[-3:].all() and abs(height[-1] - 0.07) < 0.01
    assert keep[:-3].sum() == 0  # the floor stays floor


def test_without_a_floor_the_nominal_band_stays():
    """Too few floor points: heights from the nominal floor and height_min everywhere."""
    foot = np.array([[0.8, 0.0, 0.07 - 0.29]] * 3)
    fitted = FilterConfig(height_min=0.12, floor_fit=True, near_height_min=0.05)
    _, height, keep = in_band(foot, 0.29, fitted, None)
    assert not keep.any() and abs(height[0] - 0.07) < 1e-9
