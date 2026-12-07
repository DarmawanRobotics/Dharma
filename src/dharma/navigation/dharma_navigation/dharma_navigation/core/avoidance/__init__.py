"""Reactive avoidance policies, registered in POLICIES (entry point group 'dharma.avoidance')."""

from __future__ import annotations

from dharma_navigation.core.avoidance.base import (
    POLICIES,
    AvoidanceOut,
    AvoidancePolicy,
    AvoidanceShared,
)
from dharma_navigation.core.avoidance.braitenberg import BraitenbergAvoidance
from dharma_navigation.core.avoidance.follow_gap import FollowGapAvoidance
from dharma_navigation.core.avoidance.potential_field import PotentialFieldAvoidance
from dharma_navigation.core.avoidance.vfh import VfhAvoidance

__all__ = [
    'POLICIES',
    'AvoidanceOut',
    'AvoidancePolicy',
    'AvoidanceShared',
    'BraitenbergAvoidance',
    'FollowGapAvoidance',
    'PotentialFieldAvoidance',
    'VfhAvoidance',
]
