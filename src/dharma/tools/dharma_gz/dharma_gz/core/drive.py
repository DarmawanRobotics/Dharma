"""The S10's response to a velocity command: clamps, delay and acceleration limits (pure)."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class DriveLimits:
    """What the robot's motion controller does with a command (s10_driver and the vendor)."""

    max_vx: float = 1.67  # m/s, the driver's clamps (Software Development Guide V1.0.3-0)
    max_vy: float = 0.4
    max_wz: float = 1.0  # rad/s
    accel: float = 1.0  # m/s^2 per axis (robot.yaml limits.max_accel)
    decel: float = 1.5  # m/s^2: braking (the S10 coasts 0.3-0.4 m at 0.7-1.0 m/s)
    yaw_accel: float = 1.6  # rad/s^2 (robot.yaml limits.max_yaw_accel, measured)
    delay: float = 0.15  # s from a command to the legs starting to follow it
    timeout: float = 0.5  # s without a command: stop (the driver's watchdog)


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def _approach(current: float, target: float, up: float, down: float, dt: float) -> float:
    """Return current moved toward target at most up (speeding) or down (slowing) per s."""
    speeding = abs(target) > abs(current) and target * current >= 0.0
    step = (up if speeding else down) * dt
    if abs(target - current) <= step:
        return target
    return current + step if target > current else current - step


class Drive:
    """Commands in, the body velocity out: delayed, clamped and rate-limited."""

    def __init__(self, limits: DriveLimits | None = None):
        self.limits = limits or DriveLimits()
        self.queue: deque = deque()  # (time it takes effect, (vx, vy, wz))
        self.target = (0.0, 0.0, 0.0)
        self.velocity = (0.0, 0.0, 0.0)
        self.last_command: float | None = None

    def command(self, now: float, vx: float, vy: float, wz: float):
        """Take a command given at now (s)."""
        lim = self.limits
        cmd = (_clamp(vx, lim.max_vx), _clamp(vy, lim.max_vy), _clamp(wz, lim.max_wz))
        self.queue.append((now + lim.delay, cmd))
        self.last_command = now

    def step(self, now: float, dt: float) -> tuple[float, float, float]:
        """Return the body velocity at now after dt s."""
        lim = self.limits
        while self.queue and self.queue[0][0] <= now:
            self.target = self.queue.popleft()[1]
        if self.last_command is None or now - self.last_command > lim.timeout:
            self.target = (0.0, 0.0, 0.0)
            self.queue.clear()
        vx, vy, wz = self.velocity
        tx, ty, tw = self.target
        self.velocity = (
            _approach(vx, tx, lim.accel, lim.decel, dt),
            _approach(vy, ty, lim.accel, lim.decel, dt),
            _approach(wz, tw, lim.yaw_accel, lim.yaw_accel, dt),
        )
        return self.velocity
