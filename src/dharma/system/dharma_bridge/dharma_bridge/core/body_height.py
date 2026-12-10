"""The body height the robot stands at, for the state: the newest value, about once a second."""

from __future__ import annotations

import math

from dharma_bridge.core.streams import positive

EVERY_SEC = 1.0  # the state carries body_height this often
STEP_MM = 10  # and at once when it moved by more than this since the last one sent


class HeightKeeper:
    """The newest body height in mm, and when the state carries it."""

    def __init__(self):
        self._mm = None  # the newest height; None: none yet
        self._sent, self._sent_at = None, -math.inf

    def take(self, value):
        """Keep a height in m; one that is not a finite number above 0 is ignored."""
        number = positive(value)
        if number is not None:
            self._mm = round(number * 1000.0)

    def view(self, now: float) -> float | None:
        """Return body_height [m, 0.001] for the next state, or None: the state leaves it out."""
        mm = self._mm
        if mm is None:
            return None
        moved = self._sent is None or abs(mm - self._sent) > STEP_MM
        if not moved and now - self._sent_at < EVERY_SEC:
            return None
        self._sent, self._sent_at = mm, now
        return mm / 1000.0
