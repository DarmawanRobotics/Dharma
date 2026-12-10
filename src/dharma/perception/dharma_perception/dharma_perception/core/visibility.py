"""Which space the sensor heads observe: field of view, measured mask, body occlusion (pure)."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from dharma_perception.core.config_visibility import VisibilityConfig
from dharma_utils.robot import RobotProfile

COUNT_POINTS = 4096  # head liveness is counted on at most this many points, evenly spread
OVERLAP_SAMPLES = 2000  # directions the overlap of the heads' fields is measured on
MAX_OVERLAP = 0.05  # more of a head's view shared with another: warned at table build
MIN_OWN_FIELD = 0.05  # less of its view its own: liveness counted on its whole view


@dataclass(frozen=True)
class Mask:
    """Measured transmission per beam direction of one head: True where its beams return."""

    open: np.ndarray  # (elevation bins, azimuth bins) bool
    elevation_min: float  # rad, lower edge of the first elevation bin
    elevation_step: float  # rad
    azimuth_min: float  # rad, lower edge of the first azimuth bin
    azimuth_step: float  # rad

    def passes(self, elevation: np.ndarray, azimuth: np.ndarray) -> np.ndarray:
        """Return True for directions whose bin is open or lies outside the table."""
        i = np.floor((elevation - self.elevation_min) / self.elevation_step).astype(np.int64)
        turns = np.mod(azimuth - self.azimuth_min, 2.0 * math.pi)
        j = np.floor(turns / self.azimuth_step).astype(np.int64)
        rows, cols = self.open.shape
        inside = (i >= 0) & (i < rows) & (j < cols)
        out = np.ones(len(i), dtype=bool)
        out[inside] = self.open[i[inside], j[inside]]
        return out

    @staticmethod
    def load(path: str) -> Mask:
        """Read a mask written by Mask.save (visibility_mask)."""
        with np.load(path) as data:
            return Mask(
                np.asarray(data['open'], dtype=bool),
                math.radians(float(data['elevation_min_deg'])),
                math.radians(float(data['elevation_step_deg'])),
                math.radians(float(data['azimuth_min_deg'])),
                math.radians(float(data['azimuth_step_deg'])),
            )

    def save(self, path: str, **meta):
        """Write the mask as .npz, with any extra metadata arrays."""
        np.savez_compressed(
            path,
            open=self.open.astype(np.uint8),
            elevation_min_deg=math.degrees(self.elevation_min),
            elevation_step_deg=math.degrees(self.elevation_step),
            azimuth_min_deg=math.degrees(self.azimuth_min),
            azimuth_step_deg=math.degrees(self.azimuth_step),
            **meta,
        )


def directions(local: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return elevation, azimuth (rad) and range of (N, 3) points in a head frame."""
    rho = np.hypot(local[:, 0], local[:, 1])
    return (
        np.arctan2(local[:, 2], rho),
        np.arctan2(local[:, 1], local[:, 0]),
        np.hypot(rho, local[:, 2]),
    )


@dataclass(frozen=True)
class Head:
    """One sensor head: base <- head rotation, beam origin (base), field of view, mask."""

    rotation: np.ndarray  # 3x3
    origin: np.ndarray  # (3,) beam origin in base_link
    config: VisibilityConfig
    mask: Mask | None = None

    @staticmethod
    def of_mount(mount: np.ndarray, config: VisibilityConfig, mask: Mask | None = None) -> Head:
        """Build from the base <- head transform (4x4) and the shared field of view."""
        m = np.asarray(mount, dtype=float)
        origin = m[:3, 3] + m[:3, :3] @ np.asarray(config.optical_offset, dtype=float)
        return Head(m[:3, :3], origin, config, mask)

    def in_view(self, base: np.ndarray, use_mask: bool = True) -> np.ndarray:
        """Return True for (N, 3) base_link points in the field of view (and open mask bins)."""
        c = self.config
        local = (np.asarray(base, dtype=float).reshape(-1, 3) - self.origin) @ self.rotation
        el, az, r = directions(local)
        ok = (el >= math.radians(c.elevation_min_deg)) & (el <= math.radians(c.elevation_max_deg))
        ok &= (az >= math.radians(c.azimuth_min_deg)) & (az <= math.radians(c.azimuth_max_deg))
        ok &= r >= c.range_min
        if use_mask and self.mask is not None:
            ok[ok] = self.mask.passes(el[ok], az[ok])
        return ok


def occluded(origin: np.ndarray, points: np.ndarray, boxes: np.ndarray) -> np.ndarray:
    """Return True for (N, 3) points whose segment from origin crosses a box (min/max rows)."""
    d = points - origin
    out = np.zeros(len(points), dtype=bool)
    for box in boxes:
        lo, hi = box[0::2], box[1::2]
        if np.all((origin >= lo) & (origin <= hi)):
            continue  # a box holding the beam origin is the head's own housing
        t0, t1 = np.zeros(len(points)), np.full(len(points), 0.999)
        with np.errstate(divide='ignore', invalid='ignore'):
            ta, tb = (lo - origin) / d, (hi - origin) / d
        ta = np.where(d == 0.0, np.where((origin >= lo) & (origin <= hi), -np.inf, np.inf), ta)
        tb = np.where(d == 0.0, np.where((origin >= lo) & (origin <= hi), np.inf, -np.inf), tb)
        t0 = np.maximum(t0, np.minimum(ta, tb).max(axis=1))
        t1 = np.minimum(t1, np.maximum(ta, tb).min(axis=1))
        out |= t0 < t1
    return out


class VisibilityTable:
    """Static per-head table on a base_link grid: does the head see every height of a cell."""

    def __init__(self, heads: list[Head], robot: RobotProfile, extent: float):
        self.heads = heads
        c = heads[0].config if heads else VisibilityConfig()
        self.resolution = c.resolution
        self.half = math.ceil(extent / c.resolution)
        n = 2 * self.half
        centres = (np.arange(n) - self.half + 0.5) * c.resolution
        gx, gy = np.meshgrid(centres, centres)  # [row = y, column = x]
        boxes = robot.body.parts().copy()
        boxes[:, 4:6] -= robot.base_height  # heights above the floor -> base_link z
        self.seen = np.zeros((len(heads), len(c.heights), n, n), dtype=bool)
        for k, height in enumerate(c.heights):
            z = np.full(gx.size, height - robot.base_height)
            points = np.column_stack((gx.ravel(), gy.ravel(), z))
            for h, head in enumerate(heads):
                sees = head.in_view(points) & ~occluded(head.origin, points, boxes)
                self.seen[h, k] = sees.reshape(n, n)
        self._live: tuple | None = None
        self._cells = np.zeros((len(c.heights), n, n), dtype=bool)
        self.own, self.warnings = _own_fields(heads, extent)

    def seen_cells(self, live: tuple[bool, ...]) -> np.ndarray:
        """Return per height the (heights, n, n) cells some live head sees."""
        if live != self._live:
            alive = np.asarray(live, dtype=bool)
            self._cells = self.seen[alive].any(axis=0) if alive.any() else (
                np.zeros(self.seen.shape[1:], dtype=bool)
            )  # fmt: skip
            self._live = live
        return self._cells

    def visible_cells(self, live: tuple[bool, ...]) -> np.ndarray:
        """Return the (n, n) cells every height of which some live head sees."""
        return self.seen_cells(live).all(axis=0)

    def sees(self, xy: np.ndarray, live: tuple[bool, ...]) -> np.ndarray:
        """Return (N, heights): True where a live head sees base xy at that height (off: False)."""
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        cells = self.seen_cells(live)
        idx = np.floor(xy / self.resolution).astype(np.int64) + self.half
        inside = np.all((idx >= 0) & (idx < cells.shape[1]), axis=1)
        out = np.zeros((len(xy), len(cells)), dtype=bool)
        out[inside] = cells[:, idx[inside, 1], idx[inside, 0]].T
        return out

    def visible(self, xy: np.ndarray, live: tuple[bool, ...]) -> np.ndarray:
        """Return True for (N, 2) base_link points in a visible cell (outside the table: False)."""
        return self.sees(xy, live).all(axis=1)

    def live(self, base: np.ndarray, min_points: int) -> tuple[bool, ...]:
        """Return per head True when enough of the (N, 3) points lie in its own field of view."""
        base = np.asarray(base, dtype=float).reshape(-1, 3)
        stride = max(1, len(base) // COUNT_POINTS)
        sample = base[::stride]
        views = np.array([h.in_view(sample, use_mask=False) for h in self.heads]).reshape(
            len(self.heads), -1
        )
        alone = views & (views.sum(axis=0) == 1)  # only this head can have made the point
        counts = np.where(np.asarray(self.own)[:, None], alone, views).sum(axis=1) * stride
        return tuple(bool(c >= min_points) for c in counts)


def _own_fields(heads: list[Head], radius: float) -> tuple[tuple[bool, ...], list[str]]:
    """Return per head whether it has a field no other head shares, and overlap warnings."""
    k = np.arange(OVERLAP_SAMPLES) + 0.5  # an even spread of directions (Fibonacci sphere)
    z = 1.0 - 2.0 * k / OVERLAP_SAMPLES
    a = math.pi * (1.0 + math.sqrt(5.0)) * k
    rho = np.sqrt(1.0 - z * z)
    sphere = radius * np.column_stack((rho * np.cos(a), rho * np.sin(a), z))
    views = np.array([h.in_view(sphere, use_mask=False) for h in heads]).reshape(len(heads), -1)
    own, warnings = [], []
    for i, view in enumerate(views):
        shared = view & (views.sum(axis=0) > 1)
        total = max(1, int(view.sum()))
        alone = (int(view.sum()) - int(shared.sum())) / total
        own.append(alone >= MIN_OWN_FIELD)
        if shared.sum() > MAX_OVERLAP * total:
            how = (
                'liveness is counted on the part only it sees'
                if own[-1]
                else 'it has no field of its own: it reads live while another head is'
            )
            warnings.append(
                f'head {i}: {100.0 * shared.sum() / total:.0f} % of its view is shared; {how}'
            )
    return tuple(own), warnings
