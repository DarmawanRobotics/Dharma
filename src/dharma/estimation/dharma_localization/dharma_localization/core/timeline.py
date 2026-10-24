"""
Stamps of map->odom on /tf, so tf2 never interpolates across a correction.

tf2 interpolates between the two samples around a lookup time. If map->odom changed between two
periodic samples, lookups in that interval would see a blend of the old and the new value (a
ramp that maps scans to poses that never existed). A correction is therefore sent as the old
value at t - epsilon followed by the new one at t: the step happens within epsilon.
"""

from __future__ import annotations

from dharma_utils.math import Pose2D

EPSILON_SEC = 1e-3


class MapOdomTimeline:
    """The samples of map->odom to broadcast, strictly increasing in time."""

    def __init__(self, epsilon: float = EPSILON_SEC):
        self.epsilon = epsilon
        self.current: Pose2D | None = None
        self.last_stamp = -1.0

    def tick(self, now: float) -> list[tuple[Pose2D, float]]:
        """Return the periodic sample at now (none while unknown or not newer)."""
        if self.current is None or now <= self.last_stamp:
            return []
        self.last_stamp = now
        return [(self.current, now)]

    def change(self, pose: Pose2D | None, now: float) -> list[tuple[Pose2D, float]]:
        """Switch to pose at now; return the samples to send (old at now - eps, new at now)."""
        previous, self.current = self.current, pose
        if pose is None:
            return []
        now = max(now, self.last_stamp + 2.0 * self.epsilon)
        out = []
        if previous is not None and now - self.epsilon > self.last_stamp:
            out.append((previous, now - self.epsilon))
        out.append((pose, now))
        self.last_stamp = now
        return out
