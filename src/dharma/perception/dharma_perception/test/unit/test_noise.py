"""noise.*: points with too few neighbours, and fixed sensor ghosts."""

from __future__ import annotations

import numpy as np

from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.noise import dense, in_ghosts
from dharma_utils.math import default_rng


def test_off_by_default_keeps_every_point():
    assert PerceptionConfig().noise.min_points == 1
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


def test_ghost_boxes_take_the_points_inside_them():
    assert PerceptionConfig().noise.ghosts == ()
    box = (0.55, 0.65, -0.07, 0.03, 0.03, 0.12)  # the S10's front LiDAR ghost
    pts = np.array([[0.6, -0.02, 0.07], [0.6, -0.02, 0.2], [0.7, 0.0, 0.07], [0.6, 0.1, 0.07]])
    assert in_ghosts(pts, box).tolist() == [True, False, False, False]
    assert not in_ghosts(pts, ()).any()


def test_ghost_boxes_are_checked():
    from dataclasses import replace

    noise = PerceptionConfig().noise
    assert replace(noise, ghosts=(0.0, 1.0, 0.0, 1.0, 0.0)).validate()
    assert replace(noise, ghosts=(1.0, 0.0, 0.0, 1.0, 0.0, 1.0)).validate()
    assert not replace(noise, ghosts=(0.0, 1.0, 0.0, 1.0, 0.0, 1.0)).validate()
