"""The handheld's e-stop: the request topic at once, the engage service as a second path."""

from __future__ import annotations

ENGAGE_AFTER_SEC = 0.2  # no confirmation by then: call control/estop/engage
GIVE_UP_SEC = 1.0  # no confirmation by then: answer negative

WAIT = 'wait'
ENGAGE = 'engage'
DONE = 'done'
FAILED = 'failed'


class EstopJob:
    """One e-stop command: positive only once control/status reports the e-stop."""

    def __init__(self, cid: int, started: float):
        self.cid = cid
        self.started = started
        self._engage_sent = False

    def poll(self, now: float, engaged: bool) -> str:
        """Return what to do now: WAIT, ENGAGE (once), DONE or FAILED."""
        if engaged:
            return DONE
        elapsed = now - self.started
        if not self._engage_sent and elapsed >= ENGAGE_AFTER_SEC:
            self._engage_sent = True
            return ENGAGE
        return FAILED if elapsed >= GIVE_UP_SEC else WAIT


def release_refusal(reasons: tuple, source: str) -> str | None:
    """Return why the handheld may not release now, or None: it releases only its own e-stop."""
    others = [r for r in reasons if r != source]
    if others:
        return f'e-stop also engaged by: {", ".join(others)}; release it there'
    return None
