"""The emergency cone beside a narrow body: a wall in a tight gap beside it is no emergency."""

# The control mux passes static obstacles closely (dharma_control field.static_*): a wall a few
# cm beside the body must not raise EMERGENCY (held, then the retreat backs off), while
# anything dead ahead within emergency_distance still does, static or moving.

from __future__ import annotations

import math

import numpy as np
import pytest

from dharma_navigation.core.avoidance import POLICIES, AvoidanceShared
from dharma_navigation.core.scan import SectorScanData
from dharma_utils.robot import Footprint, RobotProfile

# the Lynx S10 Pro: 0.84 x 0.46 m, its stack: a 40 deg cone 0.25 m from the front edge, the
# avoidance scan in 1 deg sectors over the front 180 deg
S10 = RobotProfile(footprint=Footprint(0.42, 0.42, 0.23))
SHARED = AvoidanceShared(emergency_cone_deg=40.0, emergency_distance=0.25, smoothing=0.0)
N, START = 180, -math.pi / 2
INC = math.pi / N


def scan(points) -> SectorScanData:
    """The front scan of obstacle points (robot frame): the nearest range per sector."""
    ranges = np.full(N, 8.0)
    for x, y in points:
        i = math.floor((math.atan2(y, x) - START) / INC)
        if 0 <= i < N:
            ranges[i] = min(ranges[i], math.hypot(x, y))
    return SectorScanData.of(START, INC, 8.0, ranges)


def emergency(points) -> bool:
    policy = POLICIES.create('vfh', SHARED, robot=S10)
    return policy.update(scan(points)).emergency


@pytest.mark.parametrize('gap', [0.0, 0.01, 0.02, 0.04, 0.06])
def test_a_wall_beside_the_body_is_no_emergency(gap):
    y = S10.footprint.half_width + gap
    wall = [(x, side * y) for x in np.arange(-0.6, 2.0, 0.005) for side in (1.0, -1.0)]
    assert not emergency(wall)


@pytest.mark.parametrize('ahead', [0.02, 0.1, 0.24])
def test_an_obstacle_dead_ahead_within_the_distance_is_one(ahead):
    assert emergency([(S10.footprint.front + ahead, 0.0)])
    assert not emergency([(S10.footprint.front + 0.27, 0.0)])


def test_the_cone_stays_within_the_body_width_at_its_reach():
    reach = S10.footprint.front + SHARED.emergency_distance
    half = math.radians(SHARED.emergency_cone_deg) / 2.0
    assert reach * math.sin(half) <= S10.footprint.half_width
