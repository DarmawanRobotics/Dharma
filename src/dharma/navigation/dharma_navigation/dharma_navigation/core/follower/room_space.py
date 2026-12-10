"""The space a back-up that makes room needs: the way back, its speed, the room behind."""

from __future__ import annotations

import math

import numpy as np

from dharma_navigation.core.follower.backtrack import WayBack
from dharma_navigation.core.follower.state import FollowerState, ScanInput
from dharma_utils.math import Pose2D
from dharma_utils.safety import (
    beyond_body,
    body_contains,
    creep_reach,
    stopping_distance,
    swept_clearance,
)

S = FollowerState
DONE_M = 0.01  # the back-up ends this close to its distance
TRAIL_NEAR_M = 0.15  # the trail is the way back when it ends this close to the robot


class RoomSpace:
    """Space checks of making room (a mixin of Follower, through MakeRoomSteps)."""

    def _way_back(self, pose: Pose2D, distance: float) -> tuple[WayBack, bool]:
        """Return the way back (the trail when it ends at the robot, else straight back)."""
        trail = self.backtrack.trail
        if self.robot.can_strafe and self.phase is S.FOLLOWING and trail.poses:
            last = trail.poses[-1]
            if math.hypot(last.x - pose.x, last.y - pose.y) <= TRAIL_NEAR_M:
                way = trail.way_back(pose, distance)
                if way.length >= distance - DONE_M:
                    return way, True
        return WayBack.straight(pose, distance), False

    def _room_speed(self) -> float:
        """Return the backing-up speed: make_room.speed, backtrack.speed, unseen_speed."""
        cfg = self.config
        speed = min(cfg.make_room.speed, cfg.backtrack.speed)
        if cfg.known_free.enabled:
            speed = min(speed, cfg.known_free.unseen_speed)
        return speed

    def _rear_room(self, scan: ScanInput, unit, speed: float) -> float:
        """Return how far (m) the body goes along unit (any way) into known free space, braked."""
        ux, uy = unit
        fp, lim, safety = self.robot.footprint, self.robot.limits, self.config.safety
        if scan.blocked:
            return -math.inf
        stop = stopping_distance(speed, lim.max_decel, lim.reaction_time)
        room = swept_clearance(fp, ux, uy, scan.seen_points) - safety.stop_margin - stop
        if scan.unseen is not None and len(scan.unseen):  # directions without data
            room = min(room, swept_clearance(fp, ux, uy, scan.unseen) - stop)
        space = scan.unknown
        if space is not None and not space.empty:
            room = min(room, space.room(ux, uy) - self.config.known_free.margin - stop)
        return room

    def _unseen_turn(self, scan: ScanInput, turn, back: float) -> np.ndarray | None:
        """Return the unseen points a turn after backing up back (m) must not reach."""
        space = scan.unknown
        if space is None or space.empty:
            return None
        fp, margin = space.footprint, self.config.known_free.turn_margin
        reach = space.points(fp.reach_radius + creep_reach(self.robot.limits, turn) + back)
        reach = reach[~body_contains(fp, reach, margin)]  # every point along the rays
        return np.vstack((beyond_body(space, margin), reach))  # margin from the parts too


def way_direction(pose: Pose2D, way: WayBack) -> tuple[float, float]:
    """Return the unit direction (robot frame) from the robot to the end of way."""
    x, y, _ = way.at(way.length)
    local = pose.inverse().apply(np.array([[x, y]]))[0]
    norm = math.hypot(local[0], local[1])
    return (float(local[0] / norm), float(local[1] / norm)) if norm > 1e-6 else (-1.0, 0.0)
