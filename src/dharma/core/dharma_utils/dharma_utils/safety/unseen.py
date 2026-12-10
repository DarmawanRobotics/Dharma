"""Unseen space from perception/safety_unseen: rays beyond the body, and the newest scan of it."""

# perception/safety_unseen (dharma_interfaces/SectorScan in the layout of the safety scan) gives
# per sector where space stops being known free: >= range_max nowhere within it, NaN or <= 0
# (invalid input) everywhere. Sectors of at least MAX_RAY_STEP get rays through their centre and
# both edges; narrower ones are merged into blocks of about MAX_RAY_STEP (one ray at the block
# centre, the nearest start of its sectors): the cost stays near 180 rays at any resolution.

from __future__ import annotations

from dataclasses import dataclass, field
from functools import cached_property
import math

import numpy as np

from dharma_utils.robot import Footprint
from dharma_utils.safety.blind import UNSEEN_GAP_M, UNSEEN_STEP_M, body_edge
from dharma_utils.safety.sweep import grown, swept_clearance

TOPIC = 'perception/safety_unseen'
EDGES = np.array([-0.5, 0.0, 0.5])  # rays through the centre and both edges of a sector
MAX_RAY_STEP = math.radians(2.0)
ALL_RAYS = np.arange(0.0, 2.0 * math.pi, MAX_RAY_STEP)  # an invalid scan: unseen on every ray
INVALID = 'invalid input: unseen everywhere (motions capped), no obstacle'


@dataclass(frozen=True, eq=False)
class UnseenSpace:
    """Where space stops being known free along rays (robot frame), beyond the body."""

    footprint: Footprint
    angles: np.ndarray
    starts: np.ndarray  # m from base_link along every ray
    invalid: bool = False  # built from an invalid scan: unseen everywhere
    cache: dict = field(default_factory=dict, repr=False)

    @staticmethod
    def of(footprint: Footprint, angle_min, angle_increment, ranges, range_max) -> UnseenSpace:
        """Build from safety_unseen fields; an invalid scan is unseen right from the body."""
        r = np.asarray(ranges, dtype=float).ravel()
        values = (angle_min, angle_increment, range_max)
        valid = len(r) and all(map(math.isfinite, values)) and angle_increment != 0.0
        with np.errstate(invalid='ignore'):
            if not valid or not range_max > 0.0 or np.any(np.isnan(r) | (r <= 0.0)):
                return UnseenSpace(footprint, ALL_RAYS, _edge(footprint, ALL_RAYS), True)
        keep = np.flatnonzero(r < range_max - 1e-3)
        inc = float(angle_increment)
        group = max(1, int(MAX_RAY_STEP // abs(inc)))
        if group == 1:
            centres = angle_min + (keep + 0.5) * inc
            angles = (centres[:, None] + EDGES[None, :] * inc).ravel()
            starts = np.repeat(r[keep], len(EDGES))
        else:  # narrow sectors: blocks of `group`, each the nearest start of its sectors
            blocks, first = np.unique(keep // group, return_index=True)
            starts = np.minimum.reduceat(r[keep], first) if keep.size else np.zeros(0)
            middle = 0.5 * (blocks * group + np.minimum((blocks + 1) * group, len(r)))
            angles = angle_min + middle * inc
        return UnseenSpace(footprint, angles, np.maximum(starts, _edge(footprint, angles)))

    @property
    def empty(self) -> bool:
        """True when no unseen space is within the scan's range."""
        return self.angles.size == 0

    @cached_property
    def boundary(self) -> np.ndarray:
        """Return the nearest unseen point of every ray."""
        return _polar(self.angles, self.starts)

    def beyond(self, margin: float) -> np.ndarray:
        """Return the nearest unseen point of every ray at least margin beyond the body."""
        key = ('beyond', round(margin, 4))
        if key not in self.cache:
            edge = body_edge(grown(self.footprint, margin, margin, margin), self.angles)
            self.cache[key] = _polar(self.angles, np.maximum(self.starts, edge))
        return self.cache[key]

    def points(self, reach: float) -> np.ndarray:
        """Return unseen points every UNSEEN_STEP_M along every ray up to about reach (m)."""
        reach = math.ceil(max(reach, 0.0) / UNSEEN_STEP_M - 1e-9) * UNSEEN_STEP_M  # cached steps
        key = ('points', round(reach, 3))
        if key not in self.cache:
            near = self.starts <= reach
            steps = np.arange(0.0, reach + UNSEEN_STEP_M, UNSEEN_STEP_M)
            radii = self.starts[near, None] + steps[None, :]
            a = np.broadcast_to(self.angles[near, None], radii.shape)
            inside = (radii <= reach + UNSEEN_STEP_M).ravel()
            self.cache[key] = _polar(a.ravel()[inside], radii.ravel()[inside])
        return self.cache[key]

    def room(self, ux: float, uy: float, margin: float = 0.0) -> float:
        """Return how far (m) the body moves along the unit (ux, uy) before unseen space."""
        return swept_clearance(self.footprint, ux, uy, self.boundary, margin)


class UnseenFeed:
    """The newest safety_unseen; it applies while it is as new as the safety scan it serves."""

    def __init__(self, footprint: Footprint, base_frame: str, config):
        self.footprint, self.base, self.config = footprint, base_frame, config
        self._space: UnseenSpace | None = None
        self._stamp = -math.inf
        self._rejected = ''  # why the newest scan was not taken
        self.problem = f'no {TOPIC} received yet' if config.enabled else ''

    def update(self, frame_id: str, stamp: float, angle_min, angle_increment, ranges, range_max):
        """Store a safety_unseen scan (stamp in s); return its problem or ''."""
        if frame_id not in ('', self.base):
            self._rejected = f'frame {frame_id!r} is not the base frame {self.base!r}'
        elif not math.isfinite(stamp):
            self._rejected = 'non-finite stamp'
        else:
            args = (angle_min, angle_increment, ranges, range_max)
            self._space = UnseenSpace.of(self.footprint, *args)  # invalid: unseen everywhere
            self._stamp, self._rejected = stamp, ''
            return INVALID if self._space.invalid else ''
        self._space = None  # an older scan in another frame is no longer used either
        return self._rejected

    def space(self, scan_stamp: float) -> UnseenSpace | None:
        """Return the unseen space for the safety scan stamped scan_stamp (None: inactive)."""
        if not self.config.enabled:
            return None
        if self._space is None:
            self.problem = self._rejected or f'no {TOPIC} received yet'
            return None
        lag = scan_stamp - self._stamp
        if lag > self.config.max_age_sec:
            self.problem = f'{TOPIC} {lag:.2f} s older than the safety scan'
            return None
        self.problem = ''
        return self._space

    def status(self, scan_stamp: float) -> tuple[str, str]:
        """Return (diagnostic level, problem) now: WARN while inactive or invalid, never ERROR."""
        space = self.space(scan_stamp)
        if self.problem:
            return 'warn', f'inactive: {self.problem}'
        return ('warn', INVALID) if space is not None and space.invalid else ('ok', '')


def _edge(footprint: Footprint, angles: np.ndarray) -> np.ndarray:
    """Return the distance (m) along every ray to UNSEEN_GAP_M beyond the body and its parts."""
    g = UNSEEN_GAP_M
    edge = body_edge(grown(footprint, g, g, g), angles)
    c, s = np.cos(angles), np.sin(angles)
    for centre, box in footprint.boxes():
        half = np.array([box.front + g, box.half_width + g])
        lo, hi = centre - half, centre + half
        t_in, t_out = np.zeros(len(angles)), np.full(len(angles), math.inf)
        for d, a, b in ((c, lo[0], hi[0]), (s, lo[1], hi[1])):
            with np.errstate(divide='ignore', invalid='ignore'):
                t1, t2 = a / d, b / d
            across = np.abs(d) < 1e-12
            inside = (a <= 0.0) & (b >= 0.0)
            t_in = np.maximum(t_in, np.where(across, np.where(inside, -math.inf, math.inf),
                                              np.minimum(t1, t2)))  # fmt: skip
            t_out = np.minimum(t_out, np.where(across, math.inf, np.maximum(t1, t2)))
        hit = (t_in <= t_out) & np.isfinite(t_out)
        edge = np.where(hit, np.maximum(edge, t_out), edge)
    return edge


def _polar(angles: np.ndarray, radii: np.ndarray) -> np.ndarray:
    """Return (N, 2) points at the angles and radii."""
    return np.column_stack((radii * np.cos(angles), radii * np.sin(angles)))
