"""Making room for a turn in place: back up straight until the modelled sweep has room."""

# A body that creeps while it turns in place (robot.limits.turn_forward_*) cannot turn close to
# something ahead. When a turn the follower needs (onto the approach yaw, the route heading, at
# a corner, onto a detour) is refused by the guard, it backs up straight, keeping its heading,
# by the shortest distance the modelled sweep needs (dharma_utils.safety backup_for_turn),
# along the driven trail when it ends at the robot, then turns.
# - only into space known free: no obstacle within the braking sweep plus safety.stop_margin
#   behind, no direction without data, and no unseen space (known-free rule) there; with the
#   known-free rule on but safety_unseen missing or stale it neither starts nor moves;
# - progress is the signed distance along the way back (forward coasting counts nothing), and
#   the back-up ends only when it is reached, on make_room.timeout_sec or on a pose jump; never
#   because the obstacle ahead is no longer seen (it may be inside the self-filter band);
# - at most make_room.attempts until the robot gets MOVED_M from where the last back-up ended
#   on its own (or a backtrack ends); then it waits and backtrack takes over;
# - an EMERGENCY hold starts it only with make_room.on_emergency, within EMERGENCY_SEC of a
#   turn in place the guard let go (the creep of that turn, not someone walking in); an
#   emergency that holds the forward motion only (path_shift.emergency_slide) likewise;
# - make_room.enabled is live: switched off during a back-up, the back-up stops at once.
# A turn the guard lets go may back up a little first too (make_room.pre_turn_*, pre_turn.py).
# An EMERGENCY held long enough may back the robot away instead (retreat.*, retreat.py).

from __future__ import annotations

from dataclasses import dataclass, replace
import math

from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.backtrack import JUMP_M, SPACING_M, WayBack
from dharma_navigation.core.follower.pre_turn import PreTurnSteps
from dharma_navigation.core.follower.room_space import DONE_M, RoomSpace, way_direction
from dharma_navigation.core.follower.state import FollowerState, Inputs
from dharma_utils.math import Pose2D
from dharma_utils.safety import MIN_TURN_RATE, backup_for_turn, creeps

S = FollowerState
REFUSED_RATE = 0.05  # rad/s: the guard lets a turn go no faster than this: refused (pivots)
STILL_SPEED = 0.05  # m/s: a target this slow that turns is a turn in place
MIN_TURN = math.radians(5.0)  # a smaller turn needs no room
PLAN_PERIOD_SEC = 1.0  # a back-up not started is planned again this much later (CPU)
MOVED_M = 0.5  # driven this far on its own since the last back-up: the attempts count anew
POSE_JUMP_M = 0.2  # the pose moved this far in one tick: relocalized, the back-up ends
EMERGENCY_SEC = 0.5  # an emergency this soon after a turn in place may make room for it
INACTIVE = 'the known-free rule is inactive (no fresh safety_unseen)'
SWITCHED_OFF = 'making room: switched off (make_room.enabled false), stopped'
FIRST_OFF = 'making room: switched off (make_room.pre_turn_distance 0), stopped'


@dataclass
class MakeRoom:
    """The back-up going on, if any, and the attempts since the robot last got somewhere."""

    way: WayBack | None = None
    distance: float = 0.0
    turn: float = 0.0  # rad, the turn it makes room for
    done: float = 0.0
    seconds: float = 0.0
    on_trail: bool = False
    attempts: int = 0
    anchor: Pose2D | None = None  # where the last back-up ended
    last: Pose2D | None = None  # the pose of the last tick
    wanted: float | None = None  # rad, the turn in place asked last
    wanted_at: float = -math.inf  # s, when
    next_plan: float = -math.inf  # no plan before this time (s)
    pre: bool = False  # this back-up is the one before a turn with something near
    pre_at: Pose2D | None = None  # where it backed up (or would not) before a turn: once here
    turning: bool = False  # the guard let the wanted turn in place go: it has started

    @property
    def active(self) -> bool:
        """True while backing up to make room."""
        return self.way is not None

    def begin(self, way: WayBack, turn: float, on_trail: bool, attempt: bool = True):
        """Start backing up along way to make room for turn (not an attempt: before a turn)."""
        self.way, self.distance, self.turn, self.on_trail = way, way.length, turn, on_trail
        self.done, self.seconds, self.wanted, self.pre = 0.0, 0.0, None, not attempt
        self.attempts += int(attempt)

    def end(self, pose: Pose2D):
        """Stop backing up at pose (the attempts stay); the turn is checked again at once."""
        self.way, self.next_plan, self.anchor = None, -math.inf, pose
        self.pre_at = pose  # one back-up before a turn, not two: none first here now

    def track(self, pose: Pose2D) -> float:
        """Remember pose; return how far (m) it is from the last one."""
        last, self.last = self.last, pose
        anchor = self.anchor
        if not self.active and anchor is not None and _apart(pose, anchor) > MOVED_M:
            self.attempts, self.anchor = 0, None  # it got somewhere since the last back-up
        if not self.active and self.pre_at is not None and _apart(pose, self.pre_at) > MOVED_M:
            self.pre_at = None
        return 0.0 if last is None else _apart(pose, last)

    def reset(self):
        """Forget everything (a new start, route or lap, a backtrack ended)."""
        self.way, self.attempts, self.anchor, self.last, self.wanted = None, 0, None, None, None
        self.wanted_at, self.next_plan = -math.inf, -math.inf
        self.pre = self.turning = False
        self.pre_at = None


class MakeRoomSteps(PreTurnSteps, RoomSpace):
    """Follower steps of making room (a mixin of Follower, like Phases)."""

    def _watch_turn(self, target: Command, guarded, inputs: Inputs, pose: Pose2D) -> bool:
        """Start making room when the guard refuses the needed turn in place; True: started."""
        room, turn = self.make_room, self.turn_wanted
        room.track(pose)
        pure = target.speed <= STILL_SPEED and abs(target.wz) > 1e-6 and turn is not None
        room.wanted = turn if pure else None
        if not pure:
            room.turning = False
            return False
        room.wanted_at = inputs.now
        creeping = creeps(self.robot.limits, target.wz)
        floor = min(abs(target.wz), MIN_TURN_RATE if creeping else REFUSED_RATE)
        if abs(guarded.command.wz) >= floor - 1e-9:  # it may turn: first back up a little?
            started = not self.forward_held and self._pre_turn(inputs, pose, turn)
            room.turning = not started
            return started
        if self.forward_held and not self.config.make_room.on_emergency:
            return False  # an EMERGENCY (forward held, path shift slides) holds every back-up
        unseen = inputs.scan.unseen  # backing up does not open a direction without data
        if unseen is not None and len(unseen) and self.guard.sweeps(target, unseen):
            self.block_note = 'no room to turn: it swings into a direction without data'
            return False
        return self._start_room(inputs, pose)

    def _room_on_emergency(self, inputs: Inputs, pose: Pose2D) -> bool:
        """Start making room for the turn the robot was making when the emergency held it."""
        # off by default: an emergency holds every motion. With make_room.on_emergency, only an
        # emergency that came within EMERGENCY_SEC of a turn in place (its creep) backs it up
        room = self.make_room
        if not self.config.make_room.on_emergency or room.wanted is None:
            return False
        if inputs.now - room.wanted_at > EMERGENCY_SEC:
            room.wanted = None  # held too long: not the turn's creep, nothing to make room for
            return False
        return self._start_room(inputs, pose)

    def _start_room(self, inputs: Inputs, pose: Pose2D) -> bool:
        """Back up for the wanted turn when the modelled sweep has room after it; True: started."""
        cfg, room, scan = self.config.make_room, self.make_room, inputs.scan
        turn = room.wanted
        if not self._may_plan(inputs):
            return False
        room.next_plan = inputs.now + PLAN_PERIOD_SEC  # until it starts: planned once a second
        way, on_trail = self._way_back(pose, cfg.max_distance)
        unit = way_direction(pose, way)  # the back-up is planned straight along its chord
        rear = self._rear_room(scan, unit, self._room_speed())
        unseen = self._unseen_turn(scan, turn, cfg.max_distance)
        margin = math.radians(self.config.safety.yaw_margin_deg)
        fp, lim, points = self.robot.footprint, self.robot.limits, scan.seen_points
        b = backup_for_turn(fp, points, turn, lim, margin, cfg.max_distance, rear, unseen, unit)
        if b <= 0.0:
            return False  # the model lets it turn: something else holds it
        if math.isinf(b):
            self.block_note = (
                f'no room to turn {math.degrees(turn):+.0f} deg within {cfg.max_distance:.2f} m'
                f' back ({max(rear, 0.0):.2f} m known free behind)'
            )
            return False
        b = max(b, min(b + cfg.margin, rear, cfg.max_distance))  # model and ramp-up error
        first = self._first_distance(pose, turn)  # the legs: at least this far (one, not two)
        self._begin_room(pose, max(b, first if first <= rear else 0.0), turn, on_trail)
        return True

    def _begin_room(self, pose: Pose2D, distance: float, turn, on_trail: bool, attempt=True):
        """Start backing up distance (m) for turn (rad), along the trail when on_trail."""
        trail, room = self.backtrack.trail, self.make_room
        way = trail.way_back(pose, distance) if on_trail else WayBack.straight(pose, distance)
        if self.phase is S.APPROACHING:
            self.approach.latched = self.approach.position_reached  # back onto it after
        room.begin(way, turn, on_trail, attempt)
        self.shaper.stop()  # no forward ramp left: the back-up starts from zero

    def _may_plan(self, inputs: Inputs) -> bool:
        """Return True when a back-up for the wanted turn may be planned now."""
        cfg, room = self.config.make_room, self.make_room
        if not cfg.enabled or abs(room.wanted) < MIN_TURN:
            return False
        if self.backtrack.active or self.reverse.active:
            return False
        if room.attempts >= cfg.attempts:
            self.block_note = f'no room to turn: made room {room.attempts} times, waiting'
            return False
        if self.config.known_free.enabled and inputs.scan.unknown is None:
            self.block_note = f'no room to turn: {INACTIVE}'
            return False
        return inputs.now >= room.next_plan

    def _making_room(self, inputs: Inputs, pose: Pose2D):
        """Back up until the distance is reached (or the timeout); then turn again."""
        room, cfg = self.make_room, self.config.make_room
        if not cfg.enabled:  # switched off (a live parameter): stop at once, start over
            self._end_make_room(pose)
            room.reset()
            self.shaper.stop()
            return Command(), SWITCHED_OFF
        if room.pre and cfg.pre_turn_distance <= 0.0:  # the back-up first switched off (live)
            self._end_make_room(pose)
            self.shaper.stop()
            return Command(), FIRST_OFF
        room.seconds += inputs.dt
        jump = room.track(pose)
        room.done, off = room.way.project(pose, room.done)
        attempt = 'before the turn' if room.pre else f'attempt {room.attempts}/{cfg.attempts}'
        note = ''
        if jump > POSE_JUMP_M:
            note = f'making room: the pose jumped {jump:.2f} m'
        elif room.done >= room.distance - DONE_M:
            note = f'made room: backed up {room.done:.2f} m, turning'
            self.backtrack.watch.reset()  # the turn gets backtrack.after_sec of its own
        elif off > JUMP_M:
            note = f'making room: moved {off:.2f} m away from the way back'
        elif room.seconds > cfg.timeout_sec:
            note = f'making room: timeout after {room.done:.2f} of {room.distance:.2f} m'
        if note:
            self._end_make_room(pose)
            return Command(), f'{note} ({attempt})'
        message = self._room_message()
        if self.config.known_free.enabled and inputs.scan.unknown is None:
            return Command(), f'{message} | waiting: {INACTIVE}'
        speed = self._room_speed()
        bt = replace(self.config.backtrack, speed=speed, slow_distance=0.0)  # the guard brakes
        command = room.way.command(pose, room.done, bt, self.robot.can_strafe)
        if self.robot.can_strafe:
            command = Command(command.vx, command.vy, 0.0)  # keeps its heading: no turn, no creep
        moving = command.speed
        if moving > 1e-6:
            unit = (command.vx / moving, command.vy / moving)
            if self._rear_room(inputs.scan, unit, speed) < room.distance - room.done:
                return Command(), f'{message} | waiting: the space behind is not known free'
        return command, message

    def _room_message(self) -> str:
        """Return the status message of the back-up going on."""
        room, cfg = self.make_room, self.config.make_room
        tail = self._pre_turn_note() if room.pre else f'(attempt {room.attempts}/{cfg.attempts})'
        return (
            f'making room to turn {math.degrees(room.turn):+.0f} deg: backing up'
            f' {room.done:.2f} / {room.distance:.2f} m {tail}'
        )

    def _end_make_room(self, pose: Pose2D):
        """Stop backing up: the trail driven back is dropped, path shift goes on from here."""
        room, trail = self.make_room, self.backtrack.trail
        if room.on_trail:
            trail.rewind(room.done)
        else:  # straight back: the trail still ends where it started (toward what is ahead)
            trail.drop_ahead(pose, room.done + SPACING_M + DONE_M)
        room.end(pose)
        self._resume_here(pose)

    def _resume_here(self, pose: Pose2D):
        """After a back-up: a detour and path shift go on from where the robot is now."""
        if self.detour.active:  # the run goes on from here
            self.detour.start = self.detour.last = pose
        tracker = self.tracker
        if self.phase is S.FOLLOWING and tracker.shifting:
            shift, lateral = tracker.shift, tracker.lateral(pose)
            shift.offset = shift.target = lateral
            shift.searching = abs(lateral) > self.config.path_shift.max_offset + 1e-9


def _apart(a: Pose2D, b: Pose2D) -> float:
    """Return the distance (m) between two poses."""
    return math.hypot(a.x - b.x, a.y - b.y)
