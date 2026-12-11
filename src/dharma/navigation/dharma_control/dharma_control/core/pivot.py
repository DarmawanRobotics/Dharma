"""REMOTE turn in place: an operator's slow turn goes at least at field.pivot_min_rate."""

# A legged body walks on while it turns in place, at about the same speed whatever the yaw
# rate, so a slow turn walks a circle (the Lynx S10 creeps 0.05-0.1 m/s: a 0.4 m radius at
# 0.3 rad/s, under 0.1 m at 1.0 rad/s): it turns in place only when it turns fast. An operator's
# app may send slow turns only (0.27-0.3 rad/s). In REMOTE the gate raises the yaw rate of such a
# turn in place to pivot_min_rate (at most the robot's max_wz, the sign kept) before the health
# scale, the protective field and the known-free rule, so those check the turn the robot will
# make; what they allow goes out, they may still slow or stop it. Never raised: a command that
# translates, a turn within the deadband (stick noise, a stick let go), a zero (a disarmed or
# held source gets one from the arbiter), AUTO, and the gate's own second field check of a
# ramped output.

from __future__ import annotations

import math

from dharma_control.core.command import Command

PIVOT_MAX_SPEED = 0.02  # m/s on each axis: a translation up to this still makes a turn in place
PIVOT_DEADBAND = 0.05  # rad/s: a turn up to this is not raised


def is_pivot(cmd: Command) -> bool:
    """Return True for a turn in place: no translation (up to PIVOT_MAX_SPEED), a turn."""
    if abs(cmd.vx) > PIVOT_MAX_SPEED or abs(cmd.vy) > PIVOT_MAX_SPEED:
        return False
    return abs(cmd.wz) > PIVOT_DEADBAND


def pivot_rate(cmd: Command, min_rate: float, max_wz: float) -> Command:
    """Return cmd, a turn in place slower than min_rate raised to it (at most max_wz)."""
    rate = min(min_rate, max_wz)
    if rate <= 0.0 or abs(cmd.wz) >= rate or not is_pivot(cmd):
        return cmd
    return Command(cmd.vx, cmd.vy, math.copysign(rate, cmd.wz))
