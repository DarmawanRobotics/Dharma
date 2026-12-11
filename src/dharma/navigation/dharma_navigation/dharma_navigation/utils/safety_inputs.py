"""The follower's safety inputs: the safety scan, the avoidance output and safety_unseen."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from functools import partial
import threading

from dharma_interfaces.msg import AvoidanceCommand, SectorScan
from dharma_navigation.core.follower.state import ScanInput
from dharma_navigation.core.scan import SectorScanData, SectorView, StaticView
from dharma_navigation.utils import conversions as conv
from dharma_navigation.utils.known_free import UnseenInput
from dharma_utils.ros import COMMAND, SENSOR_LATEST
from dharma_utils.ros.time import monotonic

MOVING_TOPIC = 'perception/safety_moving'
MOVING_KEPT = 4  # moving scans kept to find the one of a safety scan (either may come first)
PAIR_WAIT_SEC = 0.1  # a safety scan without its moving scan yet: the last pair this long
PAIR_GAP_SEC = 0.25  # ... when that pair's scan came at most this much earlier
WARN_SEC = 10.0


@dataclass
class Received:
    """A safety scan as received, and its split by its moving scan once that is in."""

    view: SectorView
    blocked: bool
    at: float  # monotonic time received
    key: tuple  # stamp and frame: its moving scan has the same
    data: SectorScanData
    still: StaticView | None = None
    mismatched: bool = False


def scan_age(now: float, at: float) -> float:
    """Return the age at now of an input received at; 0 for one taken in since (another thread)."""
    return max(now - at, 0.0)


def scan_key(msg: SectorScan) -> tuple:
    """Return what a safety scan and its moving scan share: the header."""
    return msg.header.stamp.sec, msg.header.stamp.nanosec, msg.header.frame_id


class StaticPairs:
    """Pair each safety scan with its perception/safety_moving scan (the static rule)."""

    def __init__(self):
        self.scan: Received | None = None
        self.paired: Received | None = None  # the newest scan with its moving scan
        self.moving = deque(maxlen=MOVING_KEPT)  # (key, SectorScanData)

    def on_scan(self, received: Received):
        """Keep the newest safety scan and pair it if its moving scan came first."""
        self.scan = received
        self.pair()

    def on_moving(self, key: tuple, data: SectorScanData):
        """Keep a moving scan and pair the newest safety scan with it."""
        self.moving.append((key, data))
        self.pair()

    def pair(self):
        """Split the newest safety scan by its moving scan (same header, same sectors)."""
        scan = self.scan
        if scan is None or scan.still is not None or scan.mismatched:
            return
        for key, data in reversed(self.moving):
            if key == scan.key:
                scan.still = scan.data.static_view(data)
                scan.mismatched = scan.still is None
                if scan.still is not None:
                    self.paired = scan
                return

    def read(self, now: float) -> Received | None:
        """Return the scan to use: the newest, or the last pair while its moving scan is late."""
        scan, paired = self.scan, self.paired
        if scan is None or scan.still is not None or paired is None or scan.mismatched:
            return scan
        late = now - scan.at <= PAIR_WAIT_SEC and scan.at - paired.at <= PAIR_GAP_SEC
        return paired if late else scan

    def problem(self, now: float) -> str:
        """Return why the newest safety scan has no split ('' when it has, or is just in)."""
        scan = self.scan
        if scan is None or scan.still is not None:
            return ''
        if scan.mismatched:
            return f'{MOVING_TOPIC} does not match the safety scan (sectors)'
        if now - scan.at > PAIR_WAIT_SEC:
            return f'no {MOVING_TOPIC} for the safety scan (missing or stale)'
        return ''


class SafetyInputs:
    """Keep the newest safety scan, avoidance output and unseen space for the control tick."""

    def __init__(self, node, group, config, robot):
        self.node, self.robot = node, robot
        # group: not the tick's, so the inputs run beside it; what both touch is under this lock
        self.lock = threading.Lock()
        self.scan, self.avoidance = None, None  # (value(s), monotonic time received)
        sub = partial(node.create_subscription, callback_group=group)
        sub(SectorScan, 'perception/safety_scan', self.on_scan, SENSOR_LATEST)
        sub(AvoidanceCommand, 'navigation/avoidance', self.on_avoidance, COMMAND)
        self.unseen = UnseenInput(node, group, config.known_free, robot, self.lock)
        # the static rule (safety.static_enabled): which obstacles are known static. Without a
        # matching moving scan every obstacle is moving, as without the rule
        self.pairs = StaticPairs() if config.safety.static_enabled else None
        if self.pairs is not None:
            sub(SectorScan, MOVING_TOPIC, self.on_moving, SENSOR_LATEST)

    def on_scan(self, msg: SectorScan):
        """Keep the safety scan; a sector without data is an obstacle, none with data blocks."""
        robot, reach = self.robot, self.node.follower.guard.reach()
        view, blocked = conv.scan_view(msg, robot.footprint, reach, robot.frames.base)
        at = monotonic()
        data = conv.scan_data(msg) if self.pairs is not None else None
        with self.lock:
            self.scan = (view, blocked, at)
            self.unseen.on_scan(msg)
            if self.pairs is not None:
                self.pairs.on_scan(Received(view, blocked, at, scan_key(msg), data))

    def on_moving(self, msg: SectorScan):
        """Keep a perception/safety_moving scan (the nearest obstacle not known static)."""
        data = conv.scan_data(msg)
        with self.lock:
            self.pairs.on_moving(scan_key(msg), data)

    def on_avoidance(self, msg: AvoidanceCommand):
        """Keep the latest avoidance output."""
        avoidance = (conv.avoidance_out(msg), monotonic())
        with self.lock:
            self.avoidance = avoidance

    def read(self, now: float) -> tuple:
        """Return (ScanInput or None, avoidance output or None, its age in s) at monotonic now."""
        scan, avoidance, age = None, None, float('inf')
        with self.lock:
            if self.pairs is not None:
                scan = self.read_split(now)
            elif self.scan is not None:
                view, blocked, at = self.scan
                scan = ScanInput.of(view, blocked, scan_age(now, at), self.unseen.space())
            if self.avoidance is not None:
                avoidance, at = self.avoidance
                age = scan_age(now, at)
        return scan, avoidance, age

    def read_split(self, now: float) -> ScanInput | None:
        """Return the scan with its split by perception/safety_moving (none: all moving)."""
        # the caller holds the lock (read)
        received = self.pairs.read(now)
        if received is None:
            return None
        problem = self.pairs.problem(now)
        if problem:
            self.node.get_logger().warning(
                f'static rule inactive: {problem}, every obstacle is moving',
                throttle_duration_sec=WARN_SEC,
            )
        unknown = self.unseen.space()
        return ScanInput.of(
            received.view, received.blocked, scan_age(now, received.at), unknown, received.still
        )
