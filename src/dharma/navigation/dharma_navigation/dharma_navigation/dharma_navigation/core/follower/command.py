"""The last stage before publishing: envelope, smoothing, slew limits, non-finite to zero."""

from __future__ import annotations

import math

from dharma_navigation.core.controllers.base import Command
from dharma_utils.math import Ema, SlewLimiter, clamp
from dharma_utils.robot import RobotProfile


class CommandShaper:
    """
    Shape a target command into what the robot gets.

    Non-finite values become 0; vx and vy are scaled together to the robot's limits (the
    direction is kept), wz is clamped; vy is always 0 for a robot that cannot strafe. The yaw
    rate and sideways speed are low-pass filtered, then every axis is slew limited: speeding up
    at the robot's acceleration, slowing down at its braking deceleration.
    """

    def __init__(self, robot: RobotProfile, smoothing: float):
        limits = robot.limits
        self.max_vx, self.max_wz = limits.max_vx, limits.max_wz
        self.max_vy = limits.max_vy if robot.can_strafe else 0.0
        self.vx = SlewLimiter(limits.max_accel, limits.max_decel)
        self.vy = SlewLimiter(limits.max_accel, limits.max_decel)
        self.wz = SlewLimiter(limits.max_yaw_accel, limits.max_yaw_accel)
        self.smooth_vy, self.smooth_wz = Ema(smoothing), Ema(smoothing)
        self.last = Command()

    def envelope(self, target: Command) -> Command:
        """Return the target within the robot's limits (non-finite: 0)."""
        vx, vy = clamp(target.vx, -math.inf, math.inf), clamp(target.vy, -math.inf, math.inf)
        if self.max_vy <= 0.0:
            vy = 0.0
        scale = 1.0
        if abs(vx) > self.max_vx:
            scale = self.max_vx / abs(vx)
        if abs(vy) > self.max_vy and abs(vy) > 0.0:
            scale = min(scale, self.max_vy / abs(vy))
        wz = clamp(target.wz, -self.max_wz, self.max_wz)
        return Command(vx * scale, vy * scale, wz)

    def shape(self, target: Command, dt: float, smooth: bool = True) -> Command:
        """Return the command to publish for target."""
        target = self.envelope(target)
        vy, wz = target.vy, target.wz
        if smooth:
            vy, wz = self.smooth_vy.update(vy), self.smooth_wz.update(wz)
        else:
            self.smooth_vy.value, self.smooth_wz.value = vy, wz
        out = Command(self.vx.step(target.vx, dt), self.vy.step(vy, dt), self.wz.step(wz, dt))
        self.last = self.envelope(out)
        return self.last

    def hold_forward(self):
        """Stop the forward motion at once (no ramp); sideways and turning keep their ramps."""
        self.vx.reset(min(self.vx.value, 0.0))

    def stop(self) -> Command:
        """Return zero at once (no ramp) and forget the filters."""
        for limiter in (self.vx, self.vy, self.wz):
            limiter.reset(0.0)
        self.smooth_vy.reset()
        self.smooth_wz.reset()
        self.last = Command()
        return self.last
