"""Visibility model: head field of view, measured mask, body occlusion, static table."""

from __future__ import annotations

from dataclasses import replace
import math

import numpy as np
from two_heads import FRONT, HEADS, REAR, ROBOT

from dharma_perception.core.visibility import Head, Mask, VisibilityTable, occluded


def table(masks=(None, None)) -> VisibilityTable:
    heads = [Head.of_mount(m, HEADS, k) for m, k in zip((FRONT, REAR), masks)]  # same length
    return VisibilityTable(heads, ROBOT, 3.0)


def test_a_hemisphere_head_sees_ahead_of_its_optical_centre_only():
    head = Head.of_mount(FRONT, HEADS)
    assert head.origin[0] == np.float64(head.origin[0]) and abs(head.origin[0] - 0.268) < 1e-3
    points = np.array([[1.0, 0.0, -0.1], [0.25, 0.8, -0.1], [0.3, 0.8, -0.1], [0.3, 0.0, 0.0]])
    assert head.in_view(points).tolist() == [True, False, True, False]  # last: below range_min


def test_the_slab_beside_the_body_is_never_visible():
    both = (True, True)
    xy = np.array([[0.0, 0.6], [0.0, -1.5], [1.0, 0.6], [-1.0, 0.3], [0.2, 2.5]])
    assert table().visible(xy, both).tolist() == [False, False, True, True, False]
    assert table().visible(np.array([[9.0, 0.0]]), both).tolist() == [False]  # off the table


def test_a_dead_head_sees_nothing():
    xy = np.array([[1.0, 0.6], [-1.0, 0.0]])
    assert table().visible(xy, (True, False)).tolist() == [True, False]
    assert table().visible(xy, (False, False)).tolist() == [False, False]


def test_heads_are_live_with_points_in_their_field():
    t = table()
    ahead = np.tile([[2.0, 0.0, 0.0]], (300, 1))
    assert t.live(ahead, 100) == (True, False)
    assert t.live(np.vstack((ahead, -ahead)), 100) == (True, True)
    assert t.live(np.empty((0, 3)), 0) == (True, True)


def test_a_body_part_occludes_what_lies_behind_it():
    boxes = np.array([[0.44, 0.53, -0.07, 0.07, 0.01, 0.11]])
    origin = np.array([0.268, 0.0, 0.0])
    points = np.array([[0.8, 0.0, 0.1], [0.8, 0.5, 0.0], [0.48, 0.0, 0.05]])
    assert occluded(origin, points, boxes).tolist() == [True, False, True]
    inside = np.array([[0.2, 0.4, -0.1, 0.1, -0.1, 0.1]])  # holds the origin: its own housing
    assert occluded(origin, points, inside).tolist() == [False, False, False]


def test_the_guard_shadows_the_floor_ahead():
    """The guard box (0.30-0.40 m above the floor) hides the column right behind it."""
    xy = np.array([[0.9, 0.0], [0.9, 0.5]])
    seen = table().visible(xy, (True, True))
    assert seen.tolist() == [False, True]


def test_a_measured_mask_closes_beam_directions(tmp_path):
    shut = np.ones((90, 180), dtype=bool)
    shut[:, :90] = False  # azimuth 0..180 deg in the head frame: base -y (front head, y = -y)
    mask = Mask(shut, 0.0, math.radians(1.0), 0.0, math.radians(2.0))
    path = str(tmp_path / 'front.npz')
    mask.save(path, frames=np.array(12))
    loaded = Mask.load(path)
    np.testing.assert_array_equal(loaded.open, shut)
    assert abs(loaded.azimuth_step - math.radians(2.0)) < 1e-12
    xy = np.array([[1.0, -0.5], [1.0, 0.5]])
    assert table((loaded, None)).visible(xy, (True, True)).tolist() == [False, True]


def test_directions_outside_a_mask_pass():
    mask = Mask(np.zeros((10, 10), dtype=bool), 0.0, 0.01, 0.0, 0.01)
    assert mask.passes(np.array([0.05, 0.5, -0.1]), np.array([0.05, 0.05, 0.05])).tolist() == [
        False,
        True,
        True,
    ]


def test_overlapping_heads_count_liveness_on_the_part_only_each_sees():
    wide = replace(HEADS, elevation_min_deg=-30.0)  # each head sees 30 deg behind its plane
    heads = [Head.of_mount(m, wide) for m in (FRONT, REAR)]
    t = VisibilityTable(heads, ROBOT, 3.0)
    assert t.own == (True, True) and len(t.warnings) == 2 and 'shared' in t.warnings[0]
    beside = np.tile([[0.0, 2.0, 0.0]], (300, 1))  # both heads see it: nobody's evidence
    ahead = np.tile([[2.0, 0.0, 0.0]], (300, 1))
    assert t.live(beside, 100) == (False, False)
    assert t.live(np.vstack((beside, ahead)), 100) == (True, False)


def test_heads_without_a_field_of_their_own_are_warned_about():
    full = replace(HEADS, elevation_min_deg=-90.0)
    heads = [Head.of_mount(m, full) for m in (FRONT, REAR)]
    t = VisibilityTable(heads, ROBOT, 3.0)
    assert t.own == (False, False) and all('no field of its own' in w for w in t.warnings)
    assert t.live(np.tile([[2.0, 0.0, 0.0]], (300, 1)), 100) == (True, True)
    assert table().warnings == []  # the S10's hemispheres do not overlap


def test_a_mask_starting_anywhere_wraps_around():
    shut = np.ones((1, 18), dtype=bool)
    shut[0, 0] = False  # 170..190 deg
    mask = Mask(shut, 0.0, 1.0, math.radians(170.0), math.radians(20.0))
    az = np.radians([175.0, -175.0, -165.0, 165.0])
    assert mask.passes(np.full(4, 0.5), az).tolist() == [False, False, True, True]
    part = Mask(np.zeros((1, 4), dtype=bool), 0.0, 1.0, math.radians(-40.0), math.radians(20.0))
    assert part.passes(np.full(3, 0.5), np.radians([-30.0, 30.0, 90.0])).tolist() == [
        False,
        False,
        True,  # outside the measured azimuths: passes
    ]
