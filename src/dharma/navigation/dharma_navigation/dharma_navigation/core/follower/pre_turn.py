"""Backing up a little before a turn in place with something near (make_room.pre_turn_*)."""

# A legged body swings its legs beyond the modelled footprint while it turns: close to
# something it may touch it although the turn model lets the turn go. With
# make_room.pre_turn_distance > 0, a wanted turn in place of at least pre_turn_min_deg, the guard
# letting it go, with a seen obstacle within pre_turn_near beside or ahead of the body (or its
# parts), backs up pre_turn_distance first when that gives the turn more room: the turn model
# (sweep, creep, drift, front gap, as turn_fits) with the body grown by up to pre_turn_near (the
# legs) gets more clearance after it (turn_clearance), or fits only after it. Otherwise it turns
# at once: nothing near (open space), or something a straight back-up brings no further from
# (beside the body, behind), whose turn would then be refused on the way (the side cases of the
# creeping robot), or a turn the model fits neither way (the guard refuses it on the way and the
# refused turn makes room as before). Seen obstacles only: the guard keeps the turn out of unseen
# space and directions without data already, and backing up does not make the slab beside a body
# seen. Once per place (until the robot gets MOVED_M from where the last back-up ended, or from
# where it found no room behind), never once the turn has started, never while an EMERGENCY holds
# the forward motion; at a goal or stop it backs up no further than keeps the position reached
# (twice approach.position_tolerance, the approach's own hysteresis). With the space behind not
# known free for the whole distance it turns without. A back-up for a refused turn goes at least
# pre_turn_distance.

from __future__ import annotations

import math

import numpy as np

from dharma_navigation.core.follower.room_space import way_direction
from dharma_navigation.core.follower.state import FollowerState, Inputs
from dharma_utils.math import Pose2D
from dharma_utils.robot import Footprint, Limits
from dharma_utils.safety import (
    MIN_TURN_RATE,
    body_contains,
    rotation_room,
    turn_creep,
    turn_reserve,
)

S = FollowerState
CLEARANCE_STEP_M = 0.01  # turn_clearance is found to this
HELPS_M = 0.01  # a back-up that adds less clearance to the turn does not help: none
GOAL_SLACK_M = 0.02  # a back-up at a goal stays this much within the reached position
MIN_FIRST_M = 0.02  # a shorter back-up first is not worth it: none


def turn_clearance(
    footprint: Footprint, points: np.ndarray, turn: float, limits: Limits, margin: float, near
) -> float:
    """Return how far (m, up to near) the body may grow with turn still fitting; -inf: none."""
    # the check of turn_fits (the slowest rate: the widest centres, the reserve, yaw margin),
    # with drift and the front gap grown by the clearance
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    need = abs(turn) + turn_reserve(limits, turn) + margin
    centres, ahead = turn_creep(limits, turn, MIN_TURN_RATE)
    drift, front = limits.turn_drift, limits.turn_front_clearance

    def fits(grow: float) -> bool:
        room = rotation_room(footprint, p, turn, drift + grow, front + grow, centres, ahead)
        return room >= need

    if fits(near):
        return near
    if not fits(0.0):
        return -math.inf
    lo, hi = 0.0, near
    while hi - lo > CLEARANCE_STEP_M:
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if fits(mid) else (lo, mid)
    return lo


def near_body(footprint: Footprint, points: np.ndarray, near: float) -> bool:
    """Return True when a point (robot frame) is within near of the body, beside or ahead."""
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    if not len(p):
        return False
    beside_or_ahead = p[:, 0] > -footprint.rear  # what is behind a back-up only comes nearer
    return bool(np.any(body_contains(footprint, p, near) & beside_or_ahead))


class PreTurnSteps:
    """Follower steps of the back-up before a turn in place (a mixin, through MakeRoomSteps)."""

    def _first_distance(self, pose: Pose2D, turn: float) -> float:
        """Return the back-up (m) a turn of this size gets first (0: none, or done here)."""
        cfg, room = self.config.make_room, self.make_room
        if not cfg.enabled or cfg.pre_turn_distance <= 0.0 or room.pre_at is not None:
            return 0.0
        if abs(turn) < math.radians(cfg.pre_turn_min_deg) - 1e-9:
            return 0.0  # a heading correction: no back-up
        distance = min(cfg.pre_turn_distance, cfg.max_distance, self._goal_room(pose))
        return distance if distance >= MIN_FIRST_M - 1e-9 else 0.0

    def _goal_room(self, pose: Pose2D) -> float:
        """Return how far (m) it may back up at a goal or stop reached (inf: elsewhere)."""
        if self.phase is not S.APPROACHING or not self.approach.position_reached:
            return math.inf
        target = self.tracker.route.pose(self.target)
        error = math.hypot(target.x - pose.x, target.y - pose.y)
        return 2.0 * self.config.approach.position_tolerance - error - GOAL_SLACK_M

    def _helps(self, inputs: Inputs, turn: float, shift: np.ndarray) -> bool:
        """Return True when something is near the turn and backing up by shift clears it more."""
        fp, lim = self.robot.footprint, self.robot.limits
        near = self.config.make_room.pre_turn_near
        if not near_body(fp, inputs.scan.seen_obstacles, near):
            return False  # nothing within pre_turn_near of the body
        margin = math.radians(self.config.safety.yaw_margin_deg)
        points = inputs.scan.seen_points
        now = turn_clearance(fp, points, turn, lim, margin, near)
        if now >= near - 1e-9:
            return False  # the legs have room: nothing near what the turn sweeps
        return turn_clearance(fp, points - shift, turn, lim, margin, near) > now + HELPS_M

    def _pre_turn(self, inputs: Inputs, pose: Pose2D, turn: float) -> bool:
        """Back up before a turn in place the guard lets go, something near; True: started."""
        room = self.make_room
        if room.turning or self.backtrack.active or self.reverse.active:
            return False  # the turn has started (or another back-up is going on)
        if self.config.known_free.enabled and inputs.scan.unknown is None:
            return False  # the known-free rule is inactive: nothing known free behind
        distance = self._first_distance(pose, turn)
        if distance <= 0.0:
            return False
        way, on_trail = self._way_back(pose, distance)
        unit = way_direction(pose, way)
        if not self._helps(inputs, turn, distance * np.asarray(unit)):
            return False
        if self._rear_room(inputs.scan, unit, self._room_speed()) < distance - 1e-9:
            room.pre_at = pose  # not known free behind: it turns at once (asked once here)
            return False
        self._begin_room(pose, distance, turn, on_trail, attempt=False)
        return True

    def _pre_turn_note(self) -> str:
        """Return what the back-up before a turn is for, for the status message."""
        return f'first (legs: something within {self.config.make_room.pre_turn_near:.2f} m)'
