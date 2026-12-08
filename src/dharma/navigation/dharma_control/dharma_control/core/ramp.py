"""Release ramp: after a cut the output grows back from the robot's speed at the robot's limits."""

# A point that flickers in and out of the swept lane cut the output to LIMITED or STOP and gave
# the whole command back on the next scan. With the ramp the output after a cut grows by at most
# max_accel (speed) and max_yaw_accel (yaw rate) per second from the speed the robot is estimated
# to have: it follows the published outputs, at max_accel up and max_decel (max_yaw_accel) down.
# A brief cut (a flicker, a stale scan) barely slows the robot, so the output comes back almost at
# once; after a stop it grows from standstill. Every reduction passes at once, and the ramp never
# takes the output below the last one itself (a release after LIMITED). A zero the mux publishes
# itself (watchdog, e-stop, mode switch, a dropped command) counts as a cut; neutral commands
# (re-arming, a released stick) keep it, so the next motion grows from the robot's speed too. The
# ramp scales the field's output as a whole, keeping its direction and curvature; the gate checks
# the scaled command with the field again.

from __future__ import annotations

from dharma_control.core.command import ZERO, Command
from dharma_utils.robot import Limits

EPS = 1e-9
FULL_EPS = 1e-6  # a scale this close to 1 gives the command back whole (no rounding left over)
# a command after a longer gap grows as after this long (one command period of a 10 Hz source)
STEP_MAX_SEC = 0.1


class ReleaseRamp:
    """Limit how fast the output grows back after a cut or a stop (enabled or not)."""

    def __init__(self, limits: Limits, enabled: bool):
        self.enabled = enabled
        self.limits = limits
        self._out = ZERO  # the last output: what the robot follows
        self._speed = 0.0  # the robot's estimated speed (m/s) and yaw rate (rad/s) at _time
        self._yaw = 0.0
        self._time: float | None = None
        self._cut = False  # from a cut until the output reaches a moving command again

    @property
    def active(self) -> bool:
        """Return True from a cut until the output reaches a moving command again."""
        return self.enabled and self._cut

    @property
    def speed(self) -> tuple[float, float]:
        """Return the robot's estimated speed (m/s) and yaw rate magnitude (rad/s)."""
        return self._speed, self._yaw

    def limit(self, allowed: Command, now: float) -> Command:
        """Return allowed, after a cut grown from the robot's speed no faster than the limits."""
        if not self.enabled:
            return allowed
        step = self._follow(now)
        scale = self._scale(allowed, step) if self._cut else 1.0
        return allowed if scale >= 1.0 - FULL_EPS else allowed.scaled(scale)

    def sent(self, wanted: Command, out: Command, now: float):
        """Note the output published for wanted (monotonic s); a neutral wanted keeps a cut."""
        if not self.enabled:
            return
        self._follow(now)
        if wanted.speed > EPS or abs(wanted.wz) > EPS:
            self._cut = out != wanted
        self._out = out

    def stopped(self, now: float):
        """Note a zero the mux published itself: a cut, the robot brakes from its speed."""
        if self.enabled:
            self._follow(now)
            self._out, self._cut = ZERO, True

    def _follow(self, now: float) -> float:
        """Move the estimate to now along the last output; return the growth step (s)."""
        dt = 0.0 if self._time is None else max(0.0, now - self._time)
        lim, out = self.limits, self._out
        self._speed = _toward(self._speed, out.speed, lim.max_accel, lim.max_decel, dt)
        self._yaw = _toward(self._yaw, abs(out.wz), lim.max_yaw_accel, lim.max_yaw_accel, dt)
        self._time = now
        return min(dt, STEP_MAX_SEC)

    def _scale(self, allowed: Command, step: float) -> float:
        """Return the largest scale of allowed: one step above the robot, or the last output."""
        lim, last, scale = self.limits, self._out, 1.0
        if allowed.speed > EPS:
            speed = max(self._speed + lim.max_accel * step, last.speed)
            scale = min(scale, speed / allowed.speed)
        if abs(allowed.wz) > EPS:
            yaw = max(self._yaw + lim.max_yaw_accel * step, abs(last.wz))
            scale = min(scale, yaw / abs(allowed.wz))
        return scale


def _toward(value: float, target: float, up: float, down: float, dt: float) -> float:
    """Return value moved toward target by at most up * dt (rising) or down * dt (falling)."""
    if target > value:
        return min(target, value + up * dt)
    return max(target, value - down * dt)
