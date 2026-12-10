"""Odom grid: observed cells stay known free for seen_free_sec, unseen obstacles are kept."""

from __future__ import annotations

import numpy as np

from dharma_perception.core.grid import VisibilityGrid
from dharma_perception.core.sectors import SectorLayout
from dharma_perception.core.unseen import unseen_ranges
from dharma_utils.math import Pose2D
from dharma_utils.robot import Footprint

FOOT = Footprint(front=0.4, rear=0.4, half_width=0.25)


def ahead(xy):
    return xy[:, 0] > 0.3


def nothing(xy):
    return np.zeros(len(xy), dtype=bool)


def test_seen_space_stays_known_free_for_seen_free_sec():
    grid = VisibilityGrid(3.0, 0.05, 10.0, 5.0)
    grid.update(Pose2D(), 0.0, ahead, np.empty((0, 2)))
    point = np.array([[0.6, 0.0]])
    assert grid.recent(point, Pose2D(), 0.5, 1.0).tolist() == [True]
    moved = Pose2D(0.5, 0.0, 0.0)  # the point is now beside the robot, out of view
    grid.update(moved, 0.8, ahead, np.empty((0, 2)))
    assert grid.recent(np.array([[0.1, 0.0]]), moved, 0.8, 1.0).tolist() == [True]
    assert grid.recent(np.array([[0.1, 0.0]]), moved, 1.2, 1.0).tolist() == [False]


def test_an_obstacle_is_kept_while_unseen_and_cleared_when_seen_again():
    grid = VisibilityGrid(3.0, 0.05, 10.0, 0.0)
    box = np.array([[0.81, 0.01]])
    grid.update(Pose2D(), 0.0, ahead, box)
    assert len(grid.remembered(Pose2D())) == 0  # seen now: in the live scan, not remembered
    grid.update(Pose2D(), 0.1, nothing, np.empty((0, 2)))
    kept = grid.remembered(Pose2D())
    assert len(kept) == 1 and np.allclose(kept[0], [0.81, 0.01])
    grid.update(Pose2D(), 0.2, ahead, np.empty((0, 2)))  # seen again, empty: gone
    grid.update(Pose2D(), 0.3, nothing, np.empty((0, 2)))
    assert len(grid.remembered(Pose2D())) == 0


def test_unseen_obstacles_age_only_while_moving_and_decay_by_distance():
    grid = VisibilityGrid(3.0, 0.05, 2.0, 0.5)
    grid.update(Pose2D(), 0.0, nothing, np.array([[0.8, 0.0]]))
    grid.update(Pose2D(), 30.0, nothing, np.empty((0, 2)))
    assert len(grid.remembered(Pose2D())) == 1  # standing still: kept past memory_sec
    for i in range(1, 26):  # 0.04 m/s for 2.5 s of moving time
        grid.update(Pose2D(0.004 * i, 0.0, 0.0), 30.0 + 0.1 * i, nothing, np.empty((0, 2)))
    assert len(grid.remembered(Pose2D(0.1, 0.0, 0.0))) == 0  # moved for longer than memory_sec
    grid.update(Pose2D(), 33.0, nothing, np.array([[0.8, 0.0]]))
    grid.update(Pose2D(0.3, 0.0, 0.0), 33.1, nothing, np.empty((0, 2)))
    assert len(grid.remembered(Pose2D(0.3, 0.0, 0.0))) == 1
    grid.update(Pose2D(0.6, 0.0, 0.0), 33.2, nothing, np.empty((0, 2)))
    assert len(grid.remembered(Pose2D(0.6, 0.0, 0.0))) == 0  # travelled beyond memory_distance


def test_memory_sec_zero_means_no_time_limit():
    grid = VisibilityGrid(3.0, 0.05, 0.0, 0.0)
    grid.update(Pose2D(), 0.0, nothing, np.array([[0.8, 0.0]]))
    for i in range(1, 50):
        grid.update(Pose2D(0.01 * i, 0.0, 0.0), 0.1 * i, nothing, np.empty((0, 2)))
    assert len(grid.remembered(Pose2D(0.49, 0.0, 0.0))) == 1


def test_a_partly_seen_cell_clears_an_obstacle_whose_band_is_seen():
    grid = VisibilityGrid(3.0, 0.05, 10.0, 0.0, heights=(0.1, 0.25), standing=0.17)

    def upper(xy):  # the head sees 0.25 m above the floor, never 0.1 m
        return np.column_stack((np.zeros(len(xy), bool), np.ones(len(xy), bool)))

    person = np.array([[0.7, 0.0], [0.7, 0.0]])
    grid.update(Pose2D(), 0.0, nothing, person, np.array([0.12, 1.6]))
    assert len(grid.remembered(Pose2D())) == 1
    grid.update(Pose2D(), 0.1, upper, np.empty((0, 2)))  # 0.25 m seen, nobody there: gone
    assert len(grid.remembered(Pose2D())) == 0
    assert grid.recent(np.array([[0.7, 0.0]]), Pose2D(), 0.1, 1.0).tolist() == [False]
    box = np.array([[0.7, 0.0]])  # 0.15 m tall on the floor: 0.25 m sees over it
    grid.update(Pose2D(), 0.2, nothing, box, np.array([0.15]))
    grid.update(Pose2D(), 0.3, upper, np.empty((0, 2)))
    assert len(grid.remembered(Pose2D())) == 1


def test_remembered_obstacles_are_their_nearest_point():
    grid = VisibilityGrid(3.0, 0.05, 10.0, 0.0)
    grid.update(Pose2D(), 0.0, nothing, np.array([[0.81, 0.04], [0.802, 0.001]]))
    kept = grid.remembered(Pose2D())
    assert len(kept) == 1 and np.allclose(kept[0], [0.802, 0.001])


def test_the_grid_follows_the_robot_and_keeps_its_cells():
    grid = VisibilityGrid(2.0, 0.1, 100.0, 0.0)
    grid.update(Pose2D(), 0.0, nothing, np.array([[0.75, 0.0]]))
    origin = grid.origin.copy()
    far = Pose2D(0.7, 0.0, 0.0)
    grid.update(far, 0.1, nothing, np.empty((0, 2)))
    assert not np.allclose(grid.origin, origin)
    kept = grid.remembered(far)
    assert len(kept) == 1 and np.allclose(kept[0], [0.05, 0.0])
    grid.clear()
    assert len(grid.remembered(far)) == 0 and grid.origin is None


def test_unseen_ranges_start_at_the_body_edge_in_the_slab():
    layout = SectorLayout.circle(72, 0.1, 4.0)
    ranges = unseen_ranges(layout, lambda xy: np.abs(xy[:, 0]) > 0.3, FOOT, 0.05)
    bearing = layout.angle_min + (np.arange(72) + 0.5) * layout.increment
    left = np.argmin(np.abs(bearing - np.pi / 2))
    assert ranges[left] <= 0.31  # unseen right from the side of the body
    front = np.argmin(np.abs(bearing))
    assert ranges[front] == np.float32(4.0)  # no unseen space within range_max ahead
    assert ranges.dtype == np.float32 and ranges.min() > 0.0


def test_band_contact_reads_unseen_at_its_range():
    layout = SectorLayout.circle(72, 0.1, 4.0)
    contact = np.array([[0.43, 0.0], [0.44, 0.0], [0.0, 0.3]])
    ranges = unseen_ranges(layout, lambda xy: np.ones(len(xy), bool), FOOT, 0.05, contact, 2)
    assert ranges.min() == np.float32(0.44)  # the 2nd nearest; one return elsewhere: nothing
    assert int(np.sum(ranges < 4.0)) == 1
