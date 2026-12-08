"""The ingress's own figures: stick delay and cadence, batches, lock waits and each STOP."""

from __future__ import annotations

from collections import deque
import math
import time

REPORT_SEC = 10.0  # one ingress line this often, while datagrams arrive
STOP_REPORT_SEC = 1.0  # a STOP's line, with the copies that came until then
PAUSE_SEC = 0.3  # a longer gap between sticks is a pause, not a gap (drive.joy_timeout_sec)


class Meter:
    """Collect the figures; report() returns the log lines that are due."""

    def __init__(self, clock=time.time_ns, pause_sec: float = PAUSE_SEC):
        self._clock = clock  # CLOCK_REALTIME ns, the clock of the kernel's receive stamps
        self._pause_ns = pause_sec * 1e9  # sticks stopped (STOP, AUTO, a new session) or stalled
        self._since: float | None = None
        self._last_stick: int | None = None  # stamp of the newest joystick datagram
        self._stops: dict = {}  # id -> [first copy's stamp, its delay in us, copies, when]
        self._reported: deque = deque(maxlen=32)  # ids already logged: resends add no line
        self._reset()

    def _reset(self):
        self._delays, self._gaps, self._waits = [], [], []  # us, ms, us
        self._batches = self._batch_max = self._pauses = 0

    def arrival(self, stamp: int | None):
        """Take the kernel stamp of a joystick datagram: the cadence of the sticks, the pauses."""
        if stamp is None:
            return
        if self._last_stick is not None and stamp > self._last_stick:
            gap = stamp - self._last_stick
            if gap > self._pause_ns:
                self._pauses += 1  # counted, kept out of the gaps
            else:
                self._gaps.append(gap / 1e6)
        self._last_stick = stamp

    def published(self, stamp: int | None):
        """Record the delay of a stick just published, from its kernel receive stamp."""
        if stamp is not None:
            self._delays.append((self._clock() - stamp) / 1e3)

    def batch(self, size: int, waited: float | None = None):
        """Count a batch of size datagrams; waited: seconds the thread waited for the lock."""
        self._batches += 1
        self._batch_max = max(self._batch_max, size)
        if waited is not None:
            self._waits.append(waited * 1e6)

    def stop(self, cid: int, stamp: int | None, now: float):
        """Record a STOP just handled (its request published), or one more copy of it."""
        if cid in self._reported:
            return
        record = self._stops.get(cid)
        if record is not None:
            record[2] += 1
            return
        delay = None if stamp is None else (self._clock() - stamp) / 1e3
        self._stops[cid] = [stamp, delay, 1, now]

    def report(self, now: float) -> list:
        """Return the lines due: each STOP once, and the ingress line every REPORT_SEC."""
        lines = []
        for cid, (stamp, delay, copies, first) in list(self._stops.items()):
            if now - first >= STOP_REPORT_SEC:
                del self._stops[cid]
                self._reported.append(cid)
                lines.append(
                    f'estop id={cid} recv_ns={_number(stamp)} '
                    f'recv_to_request_us={_number(delay)} copies={copies}'
                )
        if self._since is None:
            self._since = now
        elif now - self._since >= REPORT_SEC:
            if self._batches:
                lines.append(self.line())
            self._since = now
            self._reset()
        return lines

    def line(self) -> str:
        """Return the ingress line of the figures collected since the last one."""
        delays, gaps, waits = self._delays, self._gaps, self._waits
        return (
            f'ingress n={len(delays)} recv_to_publish_us p50={_number(percentile(delays, 0.5))} '
            f'p99={_number(percentile(delays, 0.99))} max={_number(percentile(delays, 1.0))} '
            f'joy_gap_ms p50={_number(percentile(gaps, 0.5), 1)} '
            f'p95={_number(percentile(gaps, 0.95), 1)} max={_number(percentile(gaps, 1.0), 1)} '
            f'pauses={self._pauses} batch_max={self._batch_max} '
            f'lock_wait_us p99={_number(percentile(waits, 0.99))}'
        )


def percentile(values: list, q: float) -> float | None:
    """Return the nearest-rank q-quantile (0 to 1) of values; None when there are none."""
    if not values:
        return None
    ordered = sorted(values)
    return ordered[min(len(ordered), max(1, math.ceil(q * len(ordered)))) - 1]


def _number(value, digits: int = 0) -> str:
    return '-' if value is None else f'{value:.{digits}f}'
