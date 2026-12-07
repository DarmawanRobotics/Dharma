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


class ReorderGuard:
    """Take a counter below the highest only while the first higher one is younger than grace."""

    def __init__(self, grace_sec: float):
        self.grace_sec = grace_sec
        self._tops: list = []  # (new highest counter, when it arrived), counters increasing

    def allows(self, counter: int, now: float) -> bool:
        """Return True when counter may still be taken at now."""
        self._prune(now)
        for top, when in self._tops:
            if top > counter:
                return now - when < self.grace_sec
        return True

    def note(self, counter: int, now: float):
        """Record a taken counter (only a new highest one matters)."""
        if not self._tops or counter > self._tops[-1][0]:
            self._tops.append((counter, now))
            self._prune(now)

    def _prune(self, now: float):
        old = now - self.grace_sec
        while len(self._tops) >= 2 and self._tops[1][1] <= old:
            self._tops.pop(0)
