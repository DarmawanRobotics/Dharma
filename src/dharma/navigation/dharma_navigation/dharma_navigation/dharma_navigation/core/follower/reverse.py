"""
Backing up after the inspection at a stop point (inspection.reverse_distance_m > 0).

The robot reverses straight along its heading at inspection.reverse_speed. The motion guard
checks every command on the 360 deg safety scan (rear sectors, footprint), and the reverse
ends early once the rear is blocked. Reactive avoidance is not applied while reversing (its
emergency cone looks ahead, the way the robot leaves). Then the robot walks back onto the
route (JOINING) at the first waypoint reverse_distance_m past the stop; when the straight way
there is blocked it reports BLOCKED with the reason, so the planner replans a goal from
planner/go_to (any other route waits until the way clears).
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.state import FollowerState, Inputs
from dharma_navigation.core.sweep import swept_clearance
from dharma_utils.math import Pose2D

S = FollowerState
DONE_TOLERANCE_M = 0.01
TIMEOUT_FACTOR = 3.0
TIMEOUT_EXTRA_SEC = 5.0


@dataclass
class Reverse:
    """One back-up: where it started, how far it goes, how long it may take."""

    start: Pose2D | None = None
    distance: float = 0.0
    seconds: float = 0.0

    @property
    def active(self) -> bool:
        """True while backing up."""
        return self.start is not None

    def begin(self, pose: Pose2D, distance: float):
        """Start backing up from pose."""
        self.start, self.distance, self.seconds = pose, distance, 0.0

    def travelled(self, pose: Pose2D) -> float:
        """Return how far the robot moved backward along its starting heading (m)."""
        if self.start is None:
            return 0.0
        dx, dy = pose.x - self.start.x, pose.y - self.start.y
        return -(dx * math.cos(self.start.yaw) + dy * math.sin(self.start.yaw))

    def end(self):
        """Stop backing up."""
        self.start = None


class ReverseSteps:
    """Follower steps of the back-up (a mixin of Follower, like Phases)."""

    def _begin_reverse(self, pose: Pose2D) -> bool:
        """Start backing up after a stop point when configured; True when it started."""
        distance = self.config.inspection.reverse_distance_m
        if distance <= 0.0:
            return False
        self.reverse.begin(pose, distance)
        self._set_phase(S.JOINING)
        return True

    def _reversing(self, inputs: Inputs, pose: Pose2D):
        """Back up until the distance, a blocked rear or the timeout; then rejoin."""
        cfg = self.config.inspection
        rev = self.reverse
        rev.seconds += inputs.dt
        travelled = rev.travelled(pose)
        command = Command(-cfg.reverse_speed, 0.0, 0.0)
        rear = self.guard.limit(command, inputs.scan.guard_points, inputs.scan.blocked)
        timeout = TIMEOUT_FACTOR * rev.distance / cfg.reverse_speed + TIMEOUT_EXTRA_SEC
        note = ''
        if travelled >= rev.distance - DONE_TOLERANCE_M:
            note = f'backed up {travelled:.2f} m'
        elif rear.stalled:
            note = f'rear blocked after {max(travelled, 0.0):.2f} m'
        elif rev.seconds > timeout:
            note = f'back-up timeout after {max(travelled, 0.0):.2f} m'
        if note:
            rev.end()
            return self._rejoin(inputs, pose, note)
        return command, f'backing up from stop {self.target}: {travelled:.2f} / {rev.distance} m'

    def _rejoin(self, inputs: Inputs, pose: Pose2D, note: str):
        """Walk back onto the route past the stop; BLOCKED with the reason when the way is."""
        route = self.tracker.route
        stop = self.target
        ahead = float(route.s[stop]) + self.config.inspection.reverse_distance_m
        self.target = min(int(np.searchsorted(route.s, ahead - 1e-9)), len(route) - 1)
        self.timer = 0.0
        self.approach.reset()
        free, distance = self._way_to(route.pose(self.target), pose, inputs.scan.guard_points)
        if free < distance:
            self.block_note = (
                f'after backing up from stop {stop} the way to waypoint {self.target} is'
                f' blocked ({free:.2f} of {distance:.2f} m free)'
            )
            self.supervisor.force_blocked(pose)
        return Command(), f'{note}: joining the route at point {self.target}'

    def _way_to(self, target: Pose2D, pose: Pose2D, points) -> tuple[float, float]:
        """Return (free distance along the straight way, its length) from pose to target."""
        local = pose.between(target)
        distance = math.hypot(local.x, local.y)
        if distance < 1e-6:
            return math.inf, 0.0
        fp, margin = self.robot.footprint, self.config.safety.lateral_margin
        free = swept_clearance(fp, local.x / distance, local.y / distance, points, margin)
        return free, distance
