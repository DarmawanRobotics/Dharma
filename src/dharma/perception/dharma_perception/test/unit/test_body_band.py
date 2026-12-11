"""visibility.body_band: the unseen band beside the body reads known free, beyond it unseen."""

from __future__ import annotations

import math

import numpy as np
import pytest
from test_unseen_pipeline import frame, ready, sector
from two_heads import ROBOT, room

from dharma_perception.core.band import body_distance, near_body
from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.sectors import SectorLayout
from dharma_perception.core.unseen import UnseenRays
from dharma_utils.robot import Footprint

BODY = Footprint(front=0.47, rear=0.47, half_width=0.28)  # the two heads' robot, banded
GUARD = np.array([[0.42, 0.55, -0.09, 0.09]])
LAYOUT = SectorLayout.circle(72, 0.1, 4.0)


def never(xy):
    return np.zeros(len(xy), dtype=bool)


def rays(band: float = 0.0) -> UnseenRays:
    on = near_body(BODY, GUARD, 0.0)
    return UnseenRays(LAYOUT, on, 0.05, near_body(BODY, GUARD, band) if band else None)


def test_the_distance_from_the_body_and_its_parts():
    xy = np.array([[0.0, 0.0], [0.0, 0.40], [0.60, 0.0], [-0.57, 0.28], [0.57, 0.38]])
    d = body_distance(xy, BODY, GUARD)
    assert d == pytest.approx([0.0, 0.12, 0.05, 0.1, math.hypot(0.1, 0.1)])  # the guard first


def test_by_default_there_is_no_band():
    assert PerceptionConfig().visibility.body_band == 0.0
    plain, zero = ready(), ready(body_band=0.0)
    assert plain.seeing.rays.near is None and zero.seeing.rays.near is None
    a, b = plain.process(frame(room())), zero.process(frame(room()))
    np.testing.assert_array_equal(a.unseen, b.unseen)
    np.testing.assert_array_equal(a.safety, b.safety)


def test_the_band_beside_the_body_is_not_unseen_and_beyond_it_is():
    today = ready().process(frame(room())).unseen
    banded = ready(body_band=0.12).process(frame(room())).unseen
    for deg in (90, -90):  # the slab no head sees: today unseen right from the self-filter band
        assert today[sector(deg)] < 0.35
        # from the band's edge on: 0.28 m (banded side) + 0.12 m, not the next 5 cm sample
        assert banded[sector(deg)] == pytest.approx(0.40, abs=1e-3)
    assert banded[sector(0)] == pytest.approx(4.0)  # seen ahead: as today
    assert np.all(banded >= today - 1e-6)  # never nearer than today


def test_unseen_space_out_of_the_band_stays_as_it_is():
    def hole(xy):  # seen within 0.98 m, unseen from the 1 m sample on (behind a wall)
        return np.hypot(xy[:, 0], xy[:, 1]) < 0.98

    banded = rays(0.12).ranges(hole)
    np.testing.assert_array_equal(banded, rays().ranges(hole))
    assert banded.max() == pytest.approx(1.0)


def test_a_dead_head_leaves_its_side_unseen_from_the_body():
    # behind is never banded: someone at the tail is inside the head's minimum range
    ahead_only = room()[room()[:, 0] > 0]
    result = ready(body_band=0.12).process(frame(ahead_only))
    today = ready().process(frame(ahead_only))
    assert result.unseen[sector(180)] == pytest.approx(today.unseen[sector(180)])
    assert result.unseen[sector(0)] == pytest.approx(4.0)


def test_unseen_beside_the_body_reads_from_the_band_edge_never_ahead_or_behind():
    ranges = rays(0.12).ranges(never)
    bearings = LAYOUT.angle_min + (np.arange(72) + 0.5) * LAYOUT.increment
    # the nearest of each sector's three rays: the band edge, never a sample beyond it
    for i in (sector(90), sector(-90)):
        edge = body_distance(
            np.array([[ranges[i] * math.cos(bearings[i]), ranges[i] * math.sin(bearings[i])]]),
            BODY,
            GUARD,
        )
        assert edge[0] == pytest.approx(0.12, abs=0.01)
    # ahead of the nose and behind the tail: no band, unseen space reads from the body as today
    today = rays().ranges(never)
    assert ranges[sector(0)] == pytest.approx(today[sector(0)])
    assert ranges[sector(180)] == pytest.approx(today[sector(180)])


def test_a_sample_seen_in_the_band_reports_the_next_one_as_today():
    def seen_near(xy):  # seen up to 0.42 m beside (the 0.40 m sample, in the band), not beyond
        return np.abs(xy[:, 1]) < 0.42

    banded = rays(0.12).ranges(seen_near)
    assert banded[sector(90)] == pytest.approx(0.45)  # the first unseen sample, as today
    assert banded[sector(90)] == rays().ranges(seen_near)[sector(90)]


def test_band_returns_still_read_possibly_in_contact():
    touching = np.array([[0.02, 0.26, -0.1]] * 4)  # inside the 0.05 m side band
    result = ready(body_band=0.12).process(frame(np.vstack((room(), touching))))
    assert result.unseen[sector(90)] == pytest.approx(0.26, abs=0.01)


def test_the_band_is_measured_from_the_banded_footprint_and_the_parts():
    seeing = ready(body_band=0.1).seeing
    assert seeing.body.half_width == pytest.approx(ROBOT.footprint.half_width + 0.05)
    near = seeing.rays.near.reshape(-1)
    assert near.any()
    on = seeing.on_robot(seeing.rays.xy)
    assert not (near & on).any()  # the robot's samples are not the band's
