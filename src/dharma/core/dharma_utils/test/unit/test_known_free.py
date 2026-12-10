"""Known-free rule: caps toward unseen space, turn room, arcs, invalid scans and body parts."""

from __future__ import annotations

import math

import numpy as np
import pytest

from dharma_utils.robot import Footprint, Limits
from dharma_utils.safety import (
    KnownFreeConfig,
    UnseenSpace,
    known_free_limit,
    rotation_room,
    swept_clearance,
)
from dharma_utils.safety.known_free import Twist

S10 = Footprint(front=0.42, rear=0.42, half_width=0.21)
LIMITS = Limits(max_decel=0.5, max_yaw_accel=0.5, reaction_time=0.5)
CFG = KnownFreeConfig(enabled=True)
N = 360
INC = 2.0 * math.pi / N
RANGE_MAX = 5.0


def unseen(footprint=S10, side_slab=True, near=0.0) -> UnseenSpace:
    """Sectors like the S10: the slab |x| < 0.267 beside the body is unseen from near on."""
    theta = -math.pi + (np.arange(N) + 0.5) * INC
    ranges = np.full(N, RANGE_MAX)
    if side_slab:
        beside = np.abs(np.cos(theta)) * 0.5 < 0.267  # bearings whose ray meets the slab
        ranges[beside] = near
        ranges[beside & (near <= 0.0)] = 0.05  # unseen right from the body
    return UnseenSpace.of(footprint, -math.pi, INC, ranges, RANGE_MAX)


def limit(vx, vy, wz, space=None, config=CFG):
    return known_free_limit(Twist(vx, vy, wz), LIMITS, space or unseen(), config, 0.5)


def test_fully_seen_changes_nothing():
    space = unseen(side_slab=False)
    assert space.empty
    assert limit(0.8, 0.3, 0.9, space) == Twist(0.8, 0.3, 0.9)


def test_forward_beside_the_unseen_slab_is_not_slowed():
    assert limit(0.7, 0.0, 0.0) == Twist(0.7, 0.0, 0.0)


def test_a_slide_into_the_unseen_slab_is_capped_at_unseen_speed():
    out = limit(0.0, 0.4, 0.0)
    assert out.vy == pytest.approx(0.3) and out.vx == 0.0
    strict = limit(0.0, 0.4, 0.0, config=KnownFreeConfig(enabled=True, unseen_speed=0.0))
    assert strict == Twist(0.0, 0.0, 0.0)
    slow = limit(0.0, 0.1, 0.0)  # below the cap: as commanded (ISO 3691-4 4.8.2.1 e) i))
    assert slow.vy == pytest.approx(0.1)


def test_a_far_boundary_is_a_phantom_person_not_a_cap():
    space = unseen(near=1.6)  # seen free up to 1.6 m beside the body
    out = limit(0.0, 0.4, 0.0, space)
    assert 0.3 < out.vy <= 0.4


def test_turns_are_slowed_so_the_sweep_stays_within_the_turn_margin():
    out = limit(0.0, 0.0, 0.8)
    assert 0.0 < out.wz < 0.4  # about 10 deg of room: a slow turn, never a stop
    assert limit(0.0, 0.0, -0.8).wz == pytest.approx(-out.wz)
    wide = limit(0.0, 0.0, 0.8, config=KnownFreeConfig(enabled=True, turn_margin=0.0))
    assert abs(wide.wz) < out.wz


def test_an_arc_toward_unseen_space_slows_its_turn_only():
    out = limit(0.5, 0.0, 0.6)
    assert out.vx == pytest.approx(0.5)
    assert abs(out.wz) < 0.6


def test_an_invalid_scan_is_unseen_right_from_the_body():
    for ranges in ([math.nan] * N, [0.0] * N, []):
        space = UnseenSpace.of(S10, -math.pi, INC, ranges, RANGE_MAX)
        assert not space.empty
        assert limit(0.8, 0.0, 0.0, space).vx == pytest.approx(0.3)


def test_unseen_points_start_beyond_the_body_and_its_parts():
    guarded = Footprint(0.42, 0.42, 0.21, parts=(0.44, 0.53, -0.07, 0.07))
    theta = -math.pi + (np.arange(N) + 0.5) * INC
    space = UnseenSpace.of(guarded, -math.pi, INC, np.full(N, 0.05), RANGE_MAX)
    ahead = np.abs(theta[np.repeat(np.arange(N), 3)]) < 0.05
    assert space.starts[ahead].min() > 0.53
    assert np.all(space.starts > 0.21)
    assert len(space.points(1.0)) > len(space.boundary)


def test_parts_are_swept_and_turned_like_the_body():
    guarded = Footprint(0.42, 0.42, 0.21, parts=(0.44, 0.53, -0.07, 0.07))
    pole = np.array([[0.70, 0.0]])
    assert swept_clearance(guarded, 1.0, 0.0, pole) == pytest.approx(0.17, abs=1e-6)
    assert swept_clearance(S10, 1.0, 0.0, pole) == pytest.approx(0.28, abs=1e-6)
    near = np.array([[0.52, 0.12]])  # beyond the turning circle of the rectangle, by the guard
    assert math.isinf(rotation_room(S10, near, 1.0))
    assert 0.0 <= rotation_room(guarded, near, 1.0) < 0.2  # the guard swings into it
    assert rotation_room(guarded, near, -1.0) == pytest.approx(math.pi)  # away: not within 180
    assert guarded.reach_radius > S10.circumscribed_radius
    assert Footprint(parts=(0.1, 0.0, 0.0, 0.1)).validate()
    assert Footprint(parts=(0.1, 0.2, 0.0)).validate()
    assert not guarded.validate()
