"""Backing up a little before a turn in place with something near (make_room.pre_turn_*)."""

# A legged body swings its legs beyond the modelled footprint while it turns: close to
# something it may touch it although the turn model lets the turn go. With
# make_room.pre_turn_distance > 0, a wanted turn in place of at least pre_turn_min_deg with an
# obstacle (or unseen space, known-free rule on) within pre_turn_near beside or ahead of the
# body (or its parts) first backs up pre_turn_distance, straight or along the trail like any
# back-up that makes room. Nothing near: it turns at once. Once per place (until the robot gets
# MOVED_M from where it started backing up, or found no room behind) and never once the turn
# has started; with the space behind not known free for the whole distance it turns without
# (or makes room as before when the guard refuses it). A back-up for a refused turn goes at
# least this far too.

from __future__ import annotations

import math

import numpy as np

from dharma_navigation.core.follower.room_space import way_direction
from dharma_navigation.core.follower.state import Inputs, ScanInput
from dharma_utils.math import Pose2D
from dharma_utils.robot import Footprint
from dharma_utils.safety import body_contains


def near_body(footprint: Footprint, points: np.ndarray, near: float) -> bool:
    """Return True when a point (robot frame) is within near of the body, beside or ahead."""
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    if not len(p):
        return False
    beside_or_ahead = p[:, 0] > -footprint.rear  # what is behind a back-up only comes nearer
    return bool(np.any(body_contains(footprint, p, near) & beside_or_ahead))


class PreTurnSteps:
    """Follower steps of the back-up before a turn in place (a mixin, through MakeRoomSteps)."""

    def _pre_turn_distance(self, scan: ScanInput, turn: float) -> float:
        """Return how far (m) to back up before turn (rad) because something is near (0: none)."""
        cfg, room = self.config.make_room, self.make_room
        if not cfg.enabled or cfg.pre_turn_distance <= 0.0 or room.pre_at is not None:
            return 0.0
        if abs(turn) < math.radians(cfg.pre_turn_min_deg) - 1e-9:
            return 0.0  # a heading correction: no back-up
        fp, near = self.robot.footprint, cfg.pre_turn_near
        found = near_body(fp, scan.seen_obstacles, near)
        space = scan.unknown
        if not found and self.config.known_free.enabled and space is not None and not space.empty:
            found = near_body(fp, space.points(fp.reach_radius + near), near)
        return min(cfg.pre_turn_distance, cfg.max_distance) if found else 0.0

    def _pre_turn(self, inputs: Inputs, pose: Pose2D, turn: float) -> bool:
        """Back up before a turn in place the guard lets go, something near; True: started."""
        room = self.make_room
        if room.turning or self.backtrack.active or self.reverse.active:
            return False  # the turn has started (or another back-up is going on)
        if self.config.known_free.enabled and inputs.scan.unknown is None:
            return False  # the known-free rule is inactive: nothing known free behind
        distance = self._pre_turn_distance(inputs.scan, turn)
        if distance <= 0.0:
            return False
        way, on_trail = self._way_back(pose, distance)
        rear = self._rear_room(inputs.scan, way_direction(pose, way), self._room_speed())
        if rear < distance - 1e-9:
            room.pre_at = pose  # not known free behind: it turns at once (asked once here)
            return False
        self._begin_room(pose, distance, turn, on_trail, attempt=False)
        return True

    def _pre_turn_note(self) -> str:
        """Return what the back-up before a turn is for, for the status message."""
        return f'first (legs: something within {self.config.make_room.pre_turn_near:.2f} m)'
