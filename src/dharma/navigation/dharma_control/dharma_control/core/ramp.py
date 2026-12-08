"""Release ramp: a command the field cut or the mux stopped grows back at the robot's limits."""

# A point that flickers in and out of the swept lane cut the output to LIMITED or STOP and gave
# the whole command back on the next scan, a jerk at every flicker. With the ramp the output
# after a cut grows by at most max_accel (speed) and max_yaw_accel (yaw rate) per second until it
# reaches the command again; every reduction still passes at once. The ramp scales the field's
# output as a whole, so its direction and curvature (what the field checked) stay. A zero the mux
# publishes itself (watchdog, e-stop, mode switch) counts as a cut: the robot then starts again
# from standstill, also when a late command arrives after a long gap.

from __future__ import annotations

from dharma_control.core.command import ZERO, Command
from dharma_utils.robot import Limits

EPS = 1e-9


class ReleaseRamp:
    """Limit how fast the output grows back after a cut or a stop (enabled or not)."""

    def __init__(self, limits: Limits, enabled: bool):
        self.enabled = enabled
        self.accel = limits.max_accel
        self.yaw_accel = limits.max_yaw_accel
        self._last: Command | None = None  # the output while it is below the command
        self._time = 0.0

    @property
    def active(self) -> bool:
        """Return True while the output is below the command after a cut."""
        return self._last is not None

    def stopped(self, now: float):
        """Note a zero the mux published itself: the next command grows from standstill."""
        if self.enabled:
            self._last, self._time = ZERO, now

    def apply(self, wanted: Command, allowed: Command, now: float) -> Command:
        """Return allowed, grown back from the last cut no faster than the limits (monotonic s)."""
        if not self.enabled:
            return allowed
        out = allowed
        if self._last is not None:
            out = allowed.scaled(self._scale(allowed, max(0.0, now - self._time)))
        self._last = None if out == wanted else out
        self._time = now
        return out

    def _scale(self, allowed: Command, dt: float) -> float:
        """Return the largest scale (0..1) of allowed that grows no faster than the limits."""
        last, scale = self._last, 1.0
        if allowed.speed > EPS:
            scale = min(scale, (last.speed + self.accel * dt) / allowed.speed)
        if abs(allowed.wz) > EPS:
            scale = min(scale, (abs(last.wz) + self.yaw_accel * dt) / abs(allowed.wz))
        return scale
