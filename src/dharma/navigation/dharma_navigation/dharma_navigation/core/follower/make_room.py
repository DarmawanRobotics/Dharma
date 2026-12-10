"""Making room for a turn in place: back up straight until the modelled sweep has room."""

# A body that creeps forward while it turns in place (robot.limits.turn_forward_*) cannot turn
# close to something ahead. When a turn the follower needs (onto the approach yaw, the route
# heading, at a corner, onto a detour) is refused by the guard, it backs up straight, keeping
# its heading, by the shortest distance the modelled sweep needs (dharma_utils.safety
# backup_for_turn), along the driven trail when it ends at the robot, then turns.
# - only into space known free: no obstacle within the braking sweep plus safety.stop_margin
#   behind, no direction without data, and no unseen space (known-free rule) there;
# - progress is the signed distance along the way back (forward coasting counts nothing), and
#   the back-up ends only when it is reached, or on make_room.timeout_sec; never because the
#   obstacle ahead is no longer seen (it may be inside the self-filter band);
# - at most make_room.attempts at one place; then the robot waits and backtrack takes over.

from __future__ import annotations

from dataclasses import dataclass, replace
import math

import numpy as np

from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.backtrack import JUMP_M, WayBack
from dharma_navigation.core.follower.state import FollowerState, Inputs, ScanInput
from dharma_utils.math import Pose2D
from dharma_utils.safety import (
    backup_for_turn,
    body_contains,
    stopping_distance,
    swept_clearance,
    turn_creep,
)

S = FollowerState
REFUSED_RATE = 0.05  # rad/s: the guard lets a turn go no faster than this: refused
STILL_SPEED = 0.05  # m/s: a target this slow that turns is a turn in place
MIN_TURN = math.radians(5.0)  # a smaller turn needs no room
DONE_M = 0.01  # the back-up ends this close to its distance
TRAIL_NEAR_M = 0.15  # the trail is the way back when it ends this close to the robot
PLAN_PERIOD_SEC = 1.0  # a back-up not started is planned again this much later (CPU)


@dataclass
class MakeRoom:
    """The back-up going on, if any, and the attempts at the place it started."""

    way: WayBack | None = None
    distance: float = 0.0
    turn: float = 0.0  # rad, the turn it makes room for
    done: float = 0.0
    seconds: float = 0.0
    on_trail: bool = False
    attempts: int = 0
    at: float | None = None  # progress where the attempts started (past it: count anew)
    wanted: tuple[float, float] | None = None  # (rad, rad/s) of the last turn in place asked
    next_plan: float = -math.inf  # no plan before this time (s)

    @property
    def active(self) -> bool:
        """True while backing up to make room."""
        return self.way is not None

    def begin(self, way: WayBack, turn: float, on_trail: bool, s: float):
        """Start backing up along way to make room for turn; the robot is at progress s."""
        self.way, self.distance, self.turn, self.on_trail = way, way.length, turn, on_trail
        self.done, self.seconds, self.wanted = 0.0, 0.0, None
        self.attempts += 1
        if self.at is None:
            self.at = s

    def end(self):
        """Stop backing up (the attempts stay); the turn is checked again at once."""
        self.way, self.next_plan = None, -math.inf

    def reset(self):
        """Forget everything (a new start, route or lap)."""
        self.way, self.attempts, self.at, self.wanted = None, 0, None, None
        self.next_plan = -math.inf


class MakeRoomSteps:
    """Follower steps of making room (a mixin of Follower, like Phases)."""

    def _watch_turn(self, target: Command, guarded, inputs: Inputs, pose: Pose2D) -> bool:
        """Start making room when the guard refuses the needed turn in place; True: started."""
        room, turn = self.make_room, self.turn_wanted
        pure = target.speed <= STILL_SPEED and abs(target.wz) > 1e-6
        room.wanted = (turn, abs(target.wz)) if pure and turn is not None else None
        if room.wanted is None or room.active or abs(guarded.command.wz) >= REFUSED_RATE:
            return False
        return self._start_room(inputs, pose)

    def _room_on_emergency(self, inputs: Inputs, pose: Pose2D) -> bool:
        """Start making room for the turn the robot was making when the emergency held it."""
        # the emergency cone holds every motion ahead (path_shift.emergency_slide off): a turn
        # it was making when something came within it is made room for (backing is not held)
        return self.make_room.wanted is not None and self._start_room(inputs, pose)

    def _start_room(self, inputs: Inputs, pose: Pose2D) -> bool:
        """Back up for the wanted turn when the modelled sweep has room after it; True: started."""
        cfg, room = self.config.make_room, self.make_room
        turn, rate = room.wanted
        if not cfg.enabled or abs(turn) < MIN_TURN or self.backtrack.active or self.reverse.active:
            return False
        s = self.tracker.progress.s
        if room.at is not None and s > room.at + self.config.backtrack.min_progress:
            room.attempts, room.at = 0, None  # got past where it made room
        if room.attempts >= cfg.attempts:
            self.block_note = f'no room to turn: made room {room.attempts} times, waiting'
            return False
        if inputs.now < room.next_plan:
            return False
        room.next_plan = inputs.now + PLAN_PERIOD_SEC  # until it starts: planned once a second
        way, on_trail = self._way_back(pose, cfg.max_distance)
        unit = _direction(pose, way)  # the back-up is planned straight along its chord
        scan, lim = inputs.scan, self.robot.limits
        rear = self._rear_room(scan, unit, self._room_speed())
        unseen = self._unseen_turn(scan, turn, rate, cfg.max_distance)
        margin = math.radians(self.config.safety.yaw_margin_deg)
        b = backup_for_turn(
            self.robot.footprint, scan.seen_points, turn, lim, rate, margin, cfg.max_distance,
            rear, unseen, unit,
        )  # fmt: skip
        if b <= 0.0:
            return False  # the model lets it turn: something else holds it
        if math.isinf(b):
            self.block_note = (
                f'no room to turn {math.degrees(turn):+.0f} deg within {cfg.max_distance:.2f} m'
                f' back ({max(rear, 0.0):.2f} m known free behind)'
            )
            return False
        b = max(b, min(b + cfg.margin, rear, cfg.max_distance))  # model and ramp-up error
        trail = self.backtrack.trail
        way = trail.way_back(pose, b) if on_trail else WayBack.straight(pose, b)
        room.begin(way, turn, on_trail, s)
        self.shaper.stop()  # no forward ramp left: the back-up starts from zero
        return True

    def _making_room(self, inputs: Inputs, pose: Pose2D):
        """Back up until the distance is reached (or the timeout); then turn again."""
        room, cfg = self.make_room, self.config.make_room
        room.seconds += inputs.dt
        room.done, off = room.way.project(pose, room.done)
        attempt = f'attempt {room.attempts}/{cfg.attempts}'
        note = ''
        if room.done >= room.distance - DONE_M:
            note = f'made room: backed up {room.done:.2f} m, turning'
            self.backtrack.watch.reset()  # the turn gets backtrack.after_sec of its own
        elif off > JUMP_M:
            note = f'making room: moved {off:.2f} m away from the way back'
        elif room.seconds > cfg.timeout_sec:
            note = f'making room: timeout after {room.done:.2f} of {room.distance:.2f} m'
        if note:
            self._end_make_room(pose)
            return Command(), f'{note} ({attempt})'
        speed = self._room_speed()
        bt = replace(self.config.backtrack, speed=speed, slow_distance=0.0)  # the guard brakes
        command = room.way.command(pose, room.done, bt, self.robot.can_strafe)
        if self.robot.can_strafe:
            command = Command(command.vx, command.vy, 0.0)  # keeps its heading: no turn, no creep
        message = self._room_message()
        moving = command.speed
        if moving > 1e-6:
            unit = (command.vx / moving, command.vy / moving)
            if self._rear_room(inputs.scan, unit, speed) < room.distance - room.done:
                return Command(), f'{message} | waiting: the space behind is not known free'
        return command, message

    def _room_message(self) -> str:
        """Return the status message of the back-up going on."""
        room = self.make_room
        return (
            f'making room to turn {math.degrees(room.turn):+.0f} deg: backing up'
            f' {room.done:.2f} / {room.distance:.2f} m'
            f' (attempt {room.attempts}/{self.config.make_room.attempts})'
        )

    def _end_make_room(self, pose: Pose2D):
        """Stop backing up: the trail driven back is dropped, path shift goes on from here."""
        room = self.make_room
        if room.on_trail:
            self.backtrack.trail.rewind(room.done)
        room.end()
        tracker = self.tracker
        if self.phase is S.FOLLOWING and tracker.shifting:
            shift, lateral = tracker.shift, tracker.lateral(pose)
            shift.offset = shift.target = lateral
            shift.searching = abs(lateral) > self.config.path_shift.max_offset + 1e-9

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
        """Return how far (m) the body backs along unit into space known free, braking kept."""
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

    def _unseen_turn(self, scan: ScanInput, turn, rate, back: float) -> np.ndarray | None:
        """Return the unseen points a turn after backing up back (m) must not reach."""
        space = scan.unknown
        if space is None or space.empty:
            return None
        fp, margin = space.footprint, self.config.known_free.turn_margin
        offset, ahead = turn_creep(self.robot.limits, turn, rate)
        reach = space.points(fp.reach_radius + 2.0 * offset + ahead + back)  # along the rays
        reach = reach[~body_contains(fp, reach, margin)]
        return np.vstack((space.beyond(margin), reach))


def _direction(pose: Pose2D, way: WayBack) -> tuple[float, float]:
    """Return the unit direction (robot frame) from the robot to the end of way."""
    x, y, _ = way.at(way.length)
    local = pose.inverse().apply(np.array([[x, y]]))[0]
    norm = math.hypot(local[0], local[1])
    return (float(local[0] / norm), float(local[1] / norm)) if norm > 1e-6 else (-1.0, 0.0)
