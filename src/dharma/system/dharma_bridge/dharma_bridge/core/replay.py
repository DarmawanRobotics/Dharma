"""Replay window: every counter is taken once, none more than WINDOW behind the highest."""

from __future__ import annotations

WINDOW = 1024


class ReplayWindow:
    """The counters of one direction that arrived; mark only after the tag matched."""

    def __init__(self):
        self.top = -1
        self._seen = 0  # bit i: counter top - i arrived

    def fresh(self, counter: int) -> bool:
        """Return True when counter has not arrived and is inside the window."""
        if counter > self.top:
            return True
        behind = self.top - counter
        return behind < WINDOW and not (self._seen >> behind) & 1

    def mark(self, counter: int):
        """Record that counter arrived."""
        if counter > self.top:
            shift = counter - self.top
            self._seen = 0 if shift >= WINDOW else (self._seen << shift) & ((1 << WINDOW) - 1)
            self._seen |= 1
            self.top = counter
        else:
            self._seen |= 1 << (self.top - counter)
