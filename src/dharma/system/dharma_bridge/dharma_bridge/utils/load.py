"""The robot computer's load for the state: read on a timer of the node while a session is live."""

from __future__ import annotations

from dharma_bridge.core.load import LoadReader
from dharma_bridge.core.state import Load


class LoadSampler:
    """Reads the load every period [s] (0: never) while active() is true, else forgets it."""

    def __init__(self, node, period_sec: float, active, reader: LoadReader | None = None):
        self._node, self._active = node, active
        self.reader = reader or LoadReader()  # its files are opened at start, not in a callback
        self.latest: Load | None = None  # the last read; None while off or without a session
        self._timer = None
        self.period(period_sec)

    def period(self, period_sec: float):
        """Read every period_sec from now on; 0 stops reading and drops the figures."""
        if self._timer is not None:
            self._node.destroy_timer(self._timer)
            self._timer = None
        self._forget()
        if period_sec > 0.0:
            self._timer = self._node.every(period_sec, self._read, steady=True)

    def close(self):
        """Close the files (node shutdown); a read after it finds nothing."""
        self.reader.close()
        self.latest = None

    def _read(self):
        if self._active():
            self.latest = self.reader.read()
        else:  # the next session starts with a fresh CPU interval
            self._forget()

    def _forget(self):
        self.reader.reset()
        self.latest = None
