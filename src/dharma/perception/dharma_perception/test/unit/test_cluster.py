"""cluster.*: obstacle points with too few neighbours are noise."""

from __future__ import annotations

import numpy as np

from dharma_perception.core.cluster import dense
from dharma_perception.core.config import PerceptionConfig
from dharma_utils.math import default_rng


def test_off_by_default_keeps_every_point():
    assert PerceptionConfig().cluster.min_points == 1
    xy = np.array([[0.6, 0.0], [3.0, 1.0]])
    assert dense(xy, 0.1, 1).all()
    assert dense(np.empty((0, 2)), 0.1, 5).shape == (0,)


def test_one_to_four_points_alone_are_dropped_five_kept():
    rng = default_rng(1)
    for n in range(1, 8):
        speck = np.array([0.6, 0.1]) + rng.uniform(-0.02, 0.02, (n, 2))
        wall = np.column_stack((np.full(200, -1.0), np.linspace(-1, 1, 200)))
        kept = dense(np.vstack((speck, wall)), 0.1, 5)
        assert kept[n:].all()  # the wall
        assert kept[:n].all() == (n >= 5), n


def test_a_leg_far_off_and_points_on_cell_edges_count_their_neighbours():
    # a leg at 3 m: a handful of points over its height; neighbours across a cell edge count
    leg = np.array([[3.0, 0.0], [3.01, 0.02], [2.99, -0.01], [3.0, 0.049], [3.0, 0.051]])
    assert dense(leg, 0.1, 5).all()
    edge = np.array([[0.099, 0.0], [0.101, 0.0], [0.199, 0.0], [0.0, 0.099], [0.0, 0.101]])
    assert dense(edge, 0.1, 5).all()
    assert not dense(edge[:4], 0.1, 5).any()


def test_far_apart_points_are_not_neighbours():
    xy = np.array([[0.0, 0.0], [0.35, 0.0], [0.0, 0.35], [-0.35, 0.0], [0.0, -0.35]])
    assert not dense(xy, 0.1, 2).any()


def test_points_beyond_reach_are_kept():
    lone = np.array([[2.5, 0.0], [0.0, -3.0], [1.9, 0.0]])
    assert dense(lone, 0.1, 5, reach=2.0).tolist() == [True, True, False]
