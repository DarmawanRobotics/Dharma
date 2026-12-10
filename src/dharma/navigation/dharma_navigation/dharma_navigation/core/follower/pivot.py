"""Turns in place fast enough to stay in place: turn.pivot_min_rate with a stopping profile."""

# A legged body walks on while it turns in place, at about the same speed whatever the yaw rate
# (the Lynx S10 creeps 0.05-0.1 m/s), so a slow turn walks a circle: about 0.4 m radius at
# 0.3 rad/s, 0.2 m at 0.56, under 0.1 m at 1.0. With turn.pivot_min_rate > 0 a turn in place the
# follower commands (no translation: onto the approach or joining yaw, onto the route after a
# stop point, at a corner, onto a detour heading, the controller's own turn while it is held)
# goes at least that fast (at most robot.limits.max_wz) until a stopping profile takes over: no
# faster than sqrt(2 a (|error| - turn.coast)), a = robot.limits.max_yaw_accel, the shaper's slew
# limit too, so the turn has braked to 0 turn.coast before the heading and the robot coasts the
# rest. It only ever raises the rate the phase asks for: where the profile falls below it (the
# last degrees) the phase's own law goes on as before and stops within its tolerance, so a robot
# that coasted less than turn.coast still gets there. Not raised: a command that translates
# (heading corrections while driving), a turn away from the heading, one within TOLERANCE of it,
# a zero. Raised before the motion guard, the known-free rule and the mux's field, so they check
# the turn the robot will make and may slow or stop it as any other; the boost is computed anew
# every tick from the heading error, so a cut turn is not fought.

from __future__ import annotations

import math

from dharma_navigation.core.config.follower import TurnConfig
from dharma_navigation.core.controllers.base import Command
from dharma_utils.robot import Limits

PIVOT_MAX_SPEED = 0.02  # m/s on each axis: a translation up to this still makes a turn in place
TOLERANCE = math.radians(3.0)  # rad: a turn this close to its heading is not raised


def is_pivot(command: Command) -> bool:
    """Return True for a turn in place: no translation (up to PIVOT_MAX_SPEED), a turn."""
    if abs(command.vx) > PIVOT_MAX_SPEED or abs(command.vy) > PIVOT_MAX_SPEED:
        return False
    return command.wz != 0.0 and math.isfinite(command.wz)


def stopping_rate(error: float, coast: float, yaw_accel: float) -> float:
    """Return the fastest yaw rate (rad/s) that brakes to 0 coast (rad) before the heading."""
    return math.sqrt(2.0 * max(yaw_accel, 0.0) * max(0.0, abs(error) - coast))


def pivot_rate(
    command: Command, error: float | None, config: TurnConfig, limits: Limits
) -> Command:
    """Return command, a turn in place toward a heading error (rad) raised as turn.* allow."""
    floor = min(config.pivot_min_rate, limits.max_wz)
    if floor <= 0.0 or error is None or not math.isfinite(error) or not is_pivot(command):
        return command
    if abs(error) <= TOLERANCE or command.wz * error <= 0.0:
        return command  # at the heading, or turning away from it: as asked
    raised = min(floor, stopping_rate(error, config.coast, limits.max_yaw_accel))
    if raised <= abs(command.wz):
        return command
    return Command(command.vx, command.vy, math.copysign(raised, command.wz))
