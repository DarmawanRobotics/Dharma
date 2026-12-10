"""The grid memory: no observation in the self-filter band, held obstacles, clearing when free."""

from __future__ import annotations

import numpy as np
import pytest
from test_unseen_pipeline import frame, ready, sector
from two_heads import room

from dharma_perception.core.grid import VisibilityGrid
from dharma_utils.math import Pose2D

POST = np.array([[0.6, 0.0]])  # an obstacle point 0.6 m ahead, 0.15 m above the floor
STILL = Pose2D()


def ahead(xy):
    return xy[:, 0] > 0.3


def nothing(xy):
    return np.zeros(len(xy), dtype=bool)


def grid(**hysteresis) -> VisibilityGrid:
    return VisibilityGrid(3.0, 0.05, 10.0, 5.0, (0.15,), **hysteresis)


def seen(g: VisibilityGrid, stamp: float, sees=ahead, post: bool = False) -> int:
    """Record one cloud standing still; return how many obstacles are remembered."""
    g.update(STILL, stamp, sees, POST if post else np.empty((0, 2)), np.array([0.15]))
    return len(g.remembered(STILL))


def post(x: float) -> np.ndarray:
    """A post at x ahead of base_link, 0.09-0.39 m above the floor."""
    ys, zs = np.meshgrid(np.linspace(-0.02, 0.02, 3), np.linspace(-0.2, 0.1, 8))
    return np.column_stack((np.full(ys.size, x), ys.ravel(), zs.ravel()))


def test_an_obstacle_the_robot_drives_into_the_front_band_stays_in_the_safety_scan():
    pipeline = ready()
    first = pipeline.process(frame(np.vstack((room(), post(0.7))), Pose2D(), 0.0))
    assert first.safety[sector(0)] == pytest.approx(0.7, abs=0.01)
    # 0.25 m on, the post is 0.45 m ahead: in the self-filter band (0.42-0.47 m), filtered out
    moved = Pose2D(0.25, 0.0, 0.0)
    result = pipeline.process(frame(np.vstack((room(), post(0.45))), moved, 0.1))
    assert not (np.hypot(*result.obstacles.xy.T) < 0.6).any()  # the post is filtered out
    assert result.safety[sector(0)] == pytest.approx(0.45, abs=0.03)  # remembered


def test_returns_in_the_band_never_become_obstacles():
    pipeline = ready()
    for k in range(5):  # a guard leak standing in the band, cloud after cloud
        result = pipeline.process(frame(np.vstack((room(), post(0.45))), Pose2D(), 0.1 * k))
    assert result.safety[sector(0)] > 2.5 and len(result.remembered) == 0


def test_without_hysteresis_one_free_observation_clears():
    g = grid()
    assert seen(g, 0.0, post=True) == 0  # seen now: in the scan, not remembered
    assert seen(g, 0.1) == 0


def test_hold_sec_keeps_an_obstacle_through_missed_returns():
    g = grid(hold_sec=1.5)
    seen(g, 0.0, post=True)
    assert all(seen(g, t) == 1 for t in (0.1, 0.5, 1.4))  # a dark object, skipped clouds
    assert seen(g, 1.6) == 0


def test_clear_sec_needs_free_observations_without_a_break():
    g = grid(clear_sec=0.4)
    seen(g, 0.0, post=True)
    assert seen(g, 0.1) == 1 and seen(g, 0.3) == 1
    assert seen(g, 0.4, sees=nothing) == 1  # unseen: the free time starts again
    assert seen(g, 0.5) == 1 and seen(g, 0.8) == 1
    seen(g, 0.85, post=True)  # seen occupied: again
    assert seen(g, 0.9) == 1 and seen(g, 1.2) == 1
    assert seen(g, 1.3) == 0  # free 0.4 s since 0.9


def test_a_person_who_walks_away_clears_within_hold_and_clear_sec():
    g = grid(hold_sec=1.5, clear_sec=0.4)
    for k in range(11):
        seen(g, 0.1 * k, post=True)  # standing there for 1 s
    assert seen(g, 1.1) == 1 and seen(g, 2.4) == 1
    assert seen(g, 2.6) == 0  # 1.6 s after it was last seen, not memory_sec (10 s)


def test_an_unseen_obstacle_keeps_the_memory_rule_whatever_the_hold():
    g = grid(hold_sec=0.5, clear_sec=0.2)
    seen(g, 0.0, post=True)
    assert all(seen(g, t, sees=nothing) == 1 for t in (0.1, 1.0, 5.0))  # still: no ageing


def test_standing_still_an_unseen_obstacle_is_kept_without_still_forget_sec():
    g = grid()
    seen(g, 0.0, post=True)
    assert all(seen(g, t, sees=nothing) == 1 for t in (1.0, 30.0, 300.0))  # never ages standing


def test_standing_still_an_unseen_obstacle_is_forgotten_after_still_forget_sec():
    """A turn refused for it never moves the robot: the clock forgets it (2026-12-10, S10)."""
    g = grid(still_forget_sec=5.0)
    seen(g, 0.0, post=True)
    assert seen(g, 4.9, sees=nothing) == 1
    assert seen(g, 5.1, sees=nothing) == 0


def test_still_forget_sec_counts_from_the_last_sighting():
    g = grid(still_forget_sec=5.0)
    for t in (0.0, 3.0, 6.0):
        seen(g, t, post=True)  # seen again and again: kept
    assert seen(g, 10.9, sees=nothing) == 1
    assert seen(g, 11.1, sees=nothing) == 0
