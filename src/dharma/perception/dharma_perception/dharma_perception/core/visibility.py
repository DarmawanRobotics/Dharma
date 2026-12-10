"""Which space the sensor heads observe: field of view, measured mask, body occlusion (pure)."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from dharma_perception.core.config_visibility import VisibilityConfig
from dharma_utils.robot import RobotProfile

COUNT_POINTS = 4096  # head liveness is counted on at most this many points, evenly spread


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
        self._visible = np.zeros((n, n), dtype=bool)

    def visible_cells(self, live: tuple[bool, ...]) -> np.ndarray:
        """Return the (n, n) cells every height of which some live head sees."""
        if live != self._live:
            alive = np.asarray(live, dtype=bool)
            self._visible = self.seen[alive].any(axis=0).all(axis=0) if alive.any() else (
                np.zeros(self.seen.shape[2:], dtype=bool)
            )  # fmt: skip
            self._live = live
        return self._visible

    def visible(self, xy: np.ndarray, live: tuple[bool, ...]) -> np.ndarray:
        """Return True for (N, 2) base_link points in a visible cell (outside the table: False)."""
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        cells = self.visible_cells(live)
        idx = np.floor(xy / self.resolution).astype(np.int64) + self.half
        inside = np.all((idx >= 0) & (idx < cells.shape[0]), axis=1)
        out = np.zeros(len(xy), dtype=bool)
        out[inside] = cells[idx[inside, 1], idx[inside, 0]]
        return out

    def live(self, base: np.ndarray, min_points: int) -> tuple[bool, ...]:
        """Return per head True when enough of the (N, 3) points lie in its field of view."""
        base = np.asarray(base, dtype=float).reshape(-1, 3)
        stride = max(1, len(base) // COUNT_POINTS)
        sample = base[::stride]
        return tuple(
            int(head.in_view(sample, use_mask=False).sum()) * stride >= min_points
            for head in self.heads
        )
