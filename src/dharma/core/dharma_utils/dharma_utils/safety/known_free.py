"""Known-free rule: a braking sweep stays in space observed now or seen free lately."""

# The follower's guard and the mux's field limit commands by perception/safety_unseen (see
# dharma_utils.safety.unseen) with these functions, so they agree:
# - translation: the unseen boundary is a phantom person (the separation model of the field); a
#   command whose braking sweep still enters it is capped at unseen_speed (ISO 3691-4:2023
#   4.8.2.1 e) i): at most 0.3 m/s in a direction where detection cannot stop it before contact);
# - rotation: the swept body (its parts too) may enter unseen space by turn_margin, no farther;
#   a legged body also wanders limits.turn_drift while it turns in place: with unseen space
#   within that of the body, turn_drift_rate caps the turn (the drift is slow, never a stop);
#   a body that creeps while turning (limits.turn_forward_*, turn_lateral_*) turns about any of
#   its shifted centres and creeps on after the turn (turn.turn_creep), as for obstacles, at
#   MIN_TURN_RATE or faster (turn.settle_rate);
# - both at once: the turn is slowed until the braking arc keeps to that.

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import NamedTuple

import numpy as np

from dharma_utils.config import param
from dharma_utils.robot import Limits
from dharma_utils.safety.blind import UNSEEN_STEP_M, body_contains, brakes_into
from dharma_utils.safety.separation import separation_speed
from dharma_utils.safety.stopping import stopping_yaw_rate
from dharma_utils.safety.sweep import rotation_room
from dharma_utils.safety.turn import MIN_TURN_RATE, creep_reach, creeps, settle_rate, turn_creep
from dharma_utils.safety.unseen import TOPIC, UnseenFeed, UnseenSpace

__all__ = ['TOPIC', 'KnownFreeConfig', 'Twist', 'UnseenFeed', 'UnseenSpace', 'known_free_limit']

SCALE_STEPS = 5  # bisection steps of the turn along the braking arc (1/32 of it)
EPS = 1e-6


@dataclass(frozen=True)
class KnownFreeConfig:
    """The known-free rule on perception/safety_unseen (read-only; off: no change)."""

    enabled: bool = param(
        False,
        live=False,
        doc='limit every command to space observed now or seen free lately (safety_unseen)',
    )
    unseen_speed: float = param(
        0.3,
        min=0.0,
        max=1.0,
        unit='m/s',
        live=False,
        doc='fastest translation whose braking sweep enters unseen space (ISO 3691-4: <= 0.3)',
    )
    turn_margin: float = param(
        0.04,
        min=0.0,
        max=0.3,
        unit='m',
        live=False,
        doc='a turn may swing the body this far into unseen space (10 deg: about 4 cm)',
    )
    margin: float = param(
        0.0,
        min=0.0,
        max=1.0,
        unit='m',
        live=False,
        doc='gap kept to unseen space besides the phantom person allowance',
    )
    turn_drift_rate: float = param(
        0.0,
        min=0.0,
        max=3.0,
        unit='rad/s',
        live=False,
        doc='fastest turn while unseen space lies within robot.limits.turn_drift (0: off)',
    )
    max_age_sec: float = param(
        0.5,
        min=0.05,
        max=5.0,
        unit='s',
        live=False,
        doc='safety_unseen older than the safety scan by more: rule inactive, with a warning',
    )


class Twist(NamedTuple):
    """A planar command (m/s, m/s, rad/s)."""

    vx: float
    vy: float
    wz: float


def known_free_limit(
    cmd, limits: Limits, space: UnseenSpace, config: KnownFreeConfig, human_speed: float
) -> Twist:
    """Return cmd (vx, vy, wz) limited so its braking sweep keeps to known-free space."""
    vx, vy, wz = float(cmd.vx), float(cmd.vy), float(cmd.wz)
    if space.empty:
        return Twist(vx, vy, wz)
    speed = math.hypot(vx, vy)
    entered = False
    if speed > EPS:
        room = space.room(vx / speed, vy / speed) - config.margin
        allowed = separation_speed(room, limits.max_decel, limits.reaction_time, human_speed)
        if allowed < speed:
            entered = True
            allowed = max(allowed, config.unseen_speed)
            scale = min(1.0, allowed / speed)
            vx, vy, speed = vx * scale, vy * scale, speed * scale
    if abs(wz) > EPS:
        wz = _turn_limit(wz, limits, space, config)
    if entered or speed <= EPS or abs(wz) <= EPS:
        return Twist(vx, vy, wz)
    return _arc_limit(Twist(vx, vy, wz), limits, space, config)


def _turn_limit(wz: float, limits: Limits, space: UnseenSpace, config) -> float:
    """Return wz slowed so the swept body enters unseen space by turn_margin at most."""
    fp = space.footprint
    points = space.beyond(config.turn_margin)
    creeping = creeps(limits, wz)
    if fp.parts or creeping:  # a part off base_link, or a creeping body: every point along
        # the rays it may sweep (about the shifted centres the body leaves base_link)
        reach = space.points(fp.reach_radius + limits.turn_drift + creep_reach(limits, wz))
        points = np.vstack((points, reach[~body_contains(fp, reach, config.turn_margin)]))

    def allowed(rate: float, drift: float = 0.0) -> float:
        centres, ahead = turn_creep(limits, wz, rate)
        room = rotation_room(fp, points, wz, drift, 0.0, centres, ahead)
        return stopping_yaw_rate(room, limits.max_yaw_accel, limits.reaction_time)

    turn = settle_rate(allowed, wz, creeping)  # a slower turn creeps further per rad
    rate = config.turn_drift_rate
    if rate > 0.0 and limits.turn_drift > 0.0 and turn > rate:
        # the body grown by its drift: a turn that drifts into unseen space goes at rate (its
        # creep at that rate; a creeping body turns no slower than MIN_TURN_RATE)
        slow = max(rate, MIN_TURN_RATE) if creeping else rate
        if slow < turn and allowed(turn, limits.turn_drift) < allowed(turn):
            turn = slow if allowed(slow) >= slow else 0.0
    return math.copysign(turn, wz)


def _arc_limit(cmd: Twist, limits: Limits, space: UnseenSpace, config) -> Twist:
    """Slow the turn of a moving command until its braking arc keeps to known-free space."""
    fp, speed = space.footprint, math.hypot(cmd.vx, cmd.vy)
    horizon = limits.reaction_time + 0.5 * max(
        speed / limits.max_decel, abs(cmd.wz) / limits.max_yaw_accel
    )
    reach = (speed + abs(cmd.wz) * fp.reach_radius) * horizon + fp.reach_radius
    points = space.points(reach + UNSEEN_STEP_M)
    if not len(points) or not brakes_into(fp, limits, cmd, points, config.turn_margin):
        return cmd
    lo, hi = 0.0, 1.0
    for _ in range(SCALE_STEPS):
        mid = 0.5 * (lo + hi)
        if brakes_into(
            fp, limits, Twist(cmd.vx, cmd.vy, cmd.wz * mid), points, config.turn_margin
        ):
            hi = mid
        else:
            lo = mid
    out = Twist(cmd.vx, cmd.vy, cmd.wz * lo)
    if lo == 0.0 and brakes_into(fp, limits, out, points, config.turn_margin):
        scale = min(1.0, config.unseen_speed / speed)  # straight on enters too: the cap
        return Twist(out.vx * scale, out.vy * scale, 0.0)
    return out
