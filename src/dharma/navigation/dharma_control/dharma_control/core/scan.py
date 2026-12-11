"""Validated safety scan snapshots: frame, full-circle coverage, receive and stamp age, blocked."""

# perception/safety_moving (field.static_enabled) comes with every safety scan: the same header
# and sectors, each range the nearest obstacle that is not known static (moving >= scan). A
# sector whose scan range is nearer has a static obstacle there and, nearer than range_max, a
# moving one at the moving range behind it. Used only with the very scan it belongs to (the same
# stamp and sectors, received within field.scan_timeout_sec): otherwise every obstacle is moving.

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math

import numpy as np

from dharma_control.core.config import FieldConfig
from dharma_utils.safety import BLOCKED_RANGE, UnseenSpace, sector_points

NO_POINTS = np.empty((0, 2))
NO_ANGLES = np.empty(0)
SAME_RANGE = 1e-3  # m: a moving range this close to the scan's is the same obstacle (moving)


class ScanState(Enum):
    """What the newest safety scan can be used for."""

    OK = 'ok'  # fresh, in the base frame, full circle, every sector seen
    STALE = 'stale'  # none, invalid or too old: nothing is known about the surroundings
    BLIND = 'blind'  # fresh, but some sectors are blocked or unknown


@dataclass(frozen=True)
class ScanData:
    """A SectorScan as plain values (stamp in seconds of the node clock)."""

    frame_id: str
    stamp_sec: float
    angle_min: float
    angle_increment: float
    range_max: float
    ranges: np.ndarray


@dataclass(frozen=True)
class ScanView:
    """The usable part of the newest scan: obstacle points of the seen sectors (robot frame)."""

    state: ScanState
    points: np.ndarray
    blocked: int = 0
    reason: str = ''
    blocked_angles: np.ndarray = field(default_factory=lambda: NO_ANGLES)
    sector_width: float = 0.0
    sectors: int = 0  # in the scan (0: unknown)
    unseen: UnseenSpace | None = None  # known-free rule: where space is not known free
    static: np.ndarray | None = None  # per point, True: static (None: every point is moving)


class ScanMonitor:
    """Validate safety scans and report the newest one as a fail-safe view."""

    def __init__(self, base_frame: str, config: FieldConfig):
        self.base_frame = base_frame
        self.config = config
        self._points = NO_POINTS
        self._blocked = 0
        self._blocked_angles = NO_ANGLES
        self._width = 0.0
        self._sectors = 0
        self._received: float | None = None
        self._stamp = 0.0
        self._problem = 'no safety scan received yet'
        self._scan: ScanData | None = None
        self._moving: tuple | None = None  # (ScanData of safety_moving, monotonic receive time)
        self._split: tuple | None = None  # (points, static mask) of the scan and its moving one
        self.moving_problem = ''  # why the newest safety_moving does not fit its scan ('': none)
        self._rejected = ''  # why the newest safety_moving itself is invalid ('': it is not)
        self.paired_at: float | None = None  # monotonic time of the newest split (None: never)

    def update(self, scan: ScanData, received: float) -> str:
        """Store a scan received at monotonic time `received`; return its problem or ''."""
        problem = self._problem_of(scan)
        if problem:
            self._problem = problem
            return problem
        sectors = sector_points(scan.angle_min, scan.angle_increment, scan.ranges, scan.range_max)
        if not sectors.full_circle:
            self._problem = f'covers {_coverage_deg(scan):.0f} deg, a full circle is required'
            return self._problem
        self._points = sectors.points
        self._blocked = int(sectors.blocked.sum())
        index = np.flatnonzero(sectors.blocked)
        self._blocked_angles = scan.angle_min + (index + 0.5) * scan.angle_increment
        self._width = abs(scan.angle_increment)
        self._sectors = len(scan.ranges)
        self._received = received
        self._stamp = scan.stamp_sec
        self._problem = ''
        self._scan = scan
        self._pair()
        return ''

    def update_moving(self, scan: ScanData, received: float) -> str:
        """Store a safety_moving received at monotonic time; return its problem or ''."""
        self._rejected = self._problem_of(scan)
        self._moving = None if self._rejected else (scan, received)
        self._pair()
        return self.moving_problem

    def _pair(self):
        """Split the newest scan by the newest safety_moving when they belong together."""
        self._split, self.moving_problem = None, self._rejected
        if self._moving is None or self._scan is None or self._problem:
            return
        scan, moving = self._scan, self._moving[0]
        if moving.stamp_sec != scan.stamp_sec:
            return  # one of the two is still on its way: every obstacle is moving until then
        self.moving_problem = _mismatch(scan, moving)
        if not self.moving_problem:
            self._split = _split(scan, moving.ranges)
            self.paired_at = max(self._received, self._moving[1])

    @property
    def stamp(self) -> float:
        """Header stamp (s) of the newest valid scan (0 before one)."""
        return self._stamp

    def view(self, received_now: float, now: float) -> ScanView:
        """Return the scan state at monotonic received_now and node-clock now."""
        if self._problem:
            return ScanView(ScanState.STALE, NO_POINTS, reason=self._problem)
        silent = received_now - self._received
        if silent > self.config.scan_timeout_sec:
            return ScanView(ScanState.STALE, NO_POINTS, reason=f'no scan for {silent:.2f} s')
        age = now - self._stamp
        if age > self.config.scan_max_age_sec:
            return ScanView(ScanState.STALE, NO_POINTS, reason=f'scan stamp {age:.2f} s old')
        if age < -self.config.scan_clock_tolerance_sec:
            reason = f'scan stamp {-age:.2f} s in the future (clock offset?)'
            return ScanView(ScanState.STALE, NO_POINTS, reason=reason)
        points, static = self._points, None
        if self._split is not None and self._moving_fresh(received_now):
            points, static = self._split
        if self._blocked:
            reason = f'{self._blocked} blocked or unknown sectors'
            return ScanView(
                ScanState.BLIND,
                points,
                self._blocked,
                reason,
                self._blocked_angles,
                self._width,
                self._sectors,
                static=static,
            )
        return ScanView(ScanState.OK, points, static=static)

    @property
    def split(self) -> bool:
        """True while the newest scan has its safety_moving (static and moving obstacles)."""
        return self._split is not None

    def _moving_fresh(self, received_now: float) -> bool:
        return received_now - self._moving[1] <= self.config.scan_timeout_sec

    def _problem_of(self, scan: ScanData) -> str:
        if scan.frame_id != self.base_frame:
            return f'frame {scan.frame_id!r} is not the base frame {self.base_frame!r}'
        values = (scan.stamp_sec, scan.angle_min, scan.angle_increment, scan.range_max)
        if not all(math.isfinite(v) for v in values):
            return 'non-finite stamp, angles or range_max'
        if scan.angle_increment == 0.0 or scan.range_max <= 0.0:
            return 'angle_increment must not be 0 and range_max must be positive'
        if len(scan.ranges) == 0:
            return 'no sectors'
        return ''


def _coverage_deg(scan: ScanData) -> float:
    return math.degrees(abs(scan.angle_increment) * len(scan.ranges))


def _blocked(ranges: np.ndarray) -> np.ndarray:
    with np.errstate(invalid='ignore'):  # as sector_points: NaN or <= BLOCKED_RANGE
        return np.isnan(ranges) | (ranges <= BLOCKED_RANGE)


def _mismatch(scan: ScanData, moving: ScanData) -> str:
    """Return why safety_moving does not belong to the scan of its stamp ('': it does)."""
    if moving.frame_id != scan.frame_id or len(moving.ranges) != len(scan.ranges):
        return 'frame or sector count differs from the safety scan'
    same = (scan.angle_min, scan.angle_increment, scan.range_max)
    if not np.allclose((moving.angle_min, moving.angle_increment, moving.range_max), same):
        return 'angle_min, angle_increment or range_max differs from the safety scan'
    blocked = _blocked(scan.ranges)
    if np.any(blocked != _blocked(moving.ranges)):
        return 'blocked sectors differ from the safety scan'
    seen = ~blocked
    with np.errstate(invalid='ignore'):
        nearer = moving.ranges[seen] < scan.ranges[seen] - SAME_RANGE
    if np.any(nearer):
        return f'{int(nearer.sum())} sectors nearer than the safety scan'
    return ''


def _split(scan: ScanData, moving: np.ndarray) -> tuple:
    """Return (points, static mask): moving nearest, static, then moving behind static ones."""
    ranges, args = scan.ranges, (scan.angle_min, scan.angle_increment)
    with np.errstate(invalid='ignore'):
        static = ~_blocked(ranges) & (ranges < scan.range_max - 1e-3)
        static &= ~(moving <= ranges + SAME_RANGE)  # further out, or free: a static obstacle
    groups = (
        np.where(static, math.inf, ranges),  # nearest obstacle moving (blocked kept, no point)
        np.where(static, ranges, math.inf),  # static
        np.where(static, moving, math.inf),  # a moving one behind a static one
    )
    points = [sector_points(*args, r, scan.range_max).points for r in groups]
    mask = np.repeat([False, True, False], [len(p) for p in points])
    return np.vstack(points), mask
