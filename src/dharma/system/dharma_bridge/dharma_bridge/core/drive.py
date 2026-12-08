"""Sticks to velocity commands: the gate, order, clamp, the single zero and the STOP hold."""

from __future__ import annotations

from dataclasses import dataclass
import math

from dharma_bridge.core.charge import charge_refusal

ZERO = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Control:
    """What control/status said, and when it arrived (monotonic seconds)."""

    mode: str
    remote_source: str
    estop: bool
    armed: bool
    received: float


class Drive:
    """Forward each authentic stick of the live session while the mux lets this source drive."""

    def __init__(
        self,
        source: str,
        limits: tuple,
        joy_timeout_sec: float = 0.3,
        status_timeout_sec: float = 1.5,
    ):
        self.source = source
        self.limits = tuple(abs(v) for v in limits)
        self.joy_timeout_sec = joy_timeout_sec
        self.status_timeout_sec = status_timeout_sec
        self.control: Control | None = None
        self.charge = ''  # the driver's charge_state; '' when not read
        self._last_counter = -1
        self._last_stick: float | None = None  # when the newest forwarded stick arrived
        self.estop_pending = False  # a STOP not yet shown by control/status: sticks go out zero

    def on_status(self, control: Control):
        """Take a new control/status; one that shows the e-stop ends the STOP hold."""
        self.control = control
        if control.estop:
            self.estop_pending = False

    def on_charge(self, state: str):
        """Take the driver's charge_state: while a charge task runs no stick is forwarded."""
        self.charge = state

    def status_fresh(self, now: float) -> bool:
        """Return True while control/status is younger than status_timeout_sec."""
        c = self.control
        return c is not None and now - c.received <= self.status_timeout_sec

    def blocked(self, now: float, live: bool) -> str | None:
        """Return why sticks are not forwarded now, or None."""
        c = self.control
        if not live:
            return 'no session'
        if c is None:
            return 'no control status'
        if not self.status_fresh(now):
            return 'control status stale'
        if c.mode != 'remote':
            return 'not in remote'
        if c.remote_source != self.source:
            return 'another source drives'
        return 'e-stop' if c.estop else charge_refusal(self.charge)

    def on_joystick(self, values: tuple, counter: int, now: float, live: bool) -> tuple | None:
        """Return the command for one stick ASDU (zero while a STOP is held), None if dropped."""
        if counter <= self._last_counter or self.blocked(now, live) is not None:
            return None
        self._last_counter = counter
        self._last_stick = now
        if self.estop_pending:
            return ZERO
        return tuple(clamp(v, limit) for v, limit in zip(values, self.limits))

    def on_estop(self, now: float):
        """Hold the sticks at zero after a STOP, unless a fresh status shows the e-stop already."""
        shown = self.control is not None and self.control.estop and self.status_fresh(now)
        if not shown:  # no timeout: only the status, release_estop() or end() lift it
            self.estop_pending = True

    def release_estop(self):
        """End the STOP hold: estop_release found nothing engaged, the handheld drives again."""
        self.estop_pending = False

    def tick(self, now: float) -> tuple | None:
        """Return one zero when no stick was forwarded for joy_timeout_sec, else None."""
        if self._last_stick is None or now - self._last_stick <= self.joy_timeout_sec:
            return None
        self._last_stick = None
        return ZERO

    def end(self) -> tuple:
        """End the session: return one zero, start the order again and end a STOP hold."""
        self._last_counter = -1
        self._last_stick = None
        self.estop_pending = False
        return ZERO


def clamp(value: float, limit: float) -> float:
    """Return value inside [-limit, limit]; a value that is not finite becomes zero."""
    if not math.isfinite(value):
        return 0.0
    return max(-limit, min(limit, float(value)))


def mode_refusal(target: str, control: Control | None, source: str, preempt: tuple) -> str | None:
    """Return why set_mode target is refused now, or None; another source is kept unless listed."""
    if target not in ('auto', 'remote'):
        return f'unknown mode {target!r}, use auto or remote'
    if control is None:
        return 'no control status'
    other = control.remote_source
    if control.mode == 'remote' and other not in ('', source) and other not in preempt:
        return f'{other} drives the robot'
    return None
