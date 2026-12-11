"""Build a head's transmission mask from clouds recorded while the robot stands in open space."""

from __future__ import annotations

import math
from typing import Callable

import numpy as np

from dharma_perception.core.visibility import Head, Mask, directions


def owner(heads: list[Head], base: np.ndarray) -> np.ndarray:
    """Return per (N, 3) point the index of the nearest head that has it in view (-1: none)."""
    best = np.full(len(base), -1)
    nearest = np.full(len(base), np.inf)
    for i, head in enumerate(heads):
        d = np.linalg.norm(base - head.origin, axis=1)
        take = head.in_view(base, use_mask=False) & (d < nearest)
        best[take], nearest[take] = i, d[take]
    return best


def build_mask(
    clouds: list[np.ndarray],
    heads: list[Head],
    index: int,
    on_robot: Callable[[np.ndarray], np.ndarray],
    steps_deg: tuple[float, float] = (2.0, 2.0),
    min_fraction: float = 0.2,
    sky_deg: float = 5.0,
    min_region: int = 6,
    gap_deg: float = 0.0,
) -> tuple[Mask, dict]:
    """Return head index's mask: a bin is open when it returns off the robot in enough clouds."""
    head = heads[index]
    c = head.config
    el_step, az_step = (math.radians(s) for s in steps_deg)
    el0 = math.radians(c.elevation_min_deg)
    rows = max(1, math.ceil((math.radians(c.elevation_max_deg) - el0) / el_step - 1e-9))
    cols = max(1, math.ceil(2.0 * math.pi / az_step - 1e-9))
    hits = np.zeros((rows, cols), dtype=np.int64)
    for cloud in clouds:
        base = np.asarray(cloud, dtype=float).reshape(-1, 3)
        base = base[~on_robot(base)]  # a return on the body: the beam is blocked there
        mine = base[owner(heads, base) == index]
        el, az, _ = directions((mine - head.origin) @ head.rotation)
        i = np.clip(np.floor((el - el0) / el_step).astype(np.int64), 0, rows - 1)
        j = np.clip(np.floor((az + math.pi) / az_step).astype(np.int64), 0, cols - 1)
        seen = np.zeros((rows, cols), dtype=bool)
        seen[i, j] = True
        hits += seen
    need = max(1, math.ceil(min_fraction * len(clouds) - 1e-9))
    open_ = hits >= need
    # an upward beam with no return met nothing to return from (sky, far ceiling): left open
    el_c = el0 + (np.arange(rows) + 0.5) * el_step
    az_c = -math.pi + (np.arange(cols) + 0.5) * az_step
    e, a = np.meshgrid(el_c, az_c, indexing='ij')
    local = np.stack((np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)), axis=-1)
    up = (local.reshape(-1, 3) @ head.rotation.T)[:, 2].reshape(rows, cols)
    sky = (hits == 0) & (up > math.sin(math.radians(sky_deg)))
    open_ |= sky
    # a body part blocks a connected patch of directions; a lone closed bin is sampling noise
    # (rings about as far apart as the bins, dark or grazing floor returns): it is opened
    speckle = small_regions(~open_, min_region)
    open_ |= speckle
    # a dead or missing channel leaves a thin closed line along the azimuth (a closed ring), as
    # does the head's axis, where a bin's azimuth spans almost no angle: gaps, not blind zones
    gaps = ring_gaps(~open_, el_c, el_step, az_step, math.radians(gap_deg))
    open_ |= gaps
    mask = Mask(open_, el0, el_step, -math.pi, az_step)
    down = up < -0.05
    stats = {
        'clouds': len(clouds),
        'open_percent': round(100.0 * float(open_.mean()), 1),
        'downward_closed_percent': round(
            100.0 * float((~open_ & down).sum() / max(1, down.sum())), 1
        ),
        'sky_bins': int(sky.sum()),
        'speckle_opened': int(speckle.sum()),
        'gaps_opened': int(gaps.sum()),
    }
    return mask, stats


def ring_gaps(
    closed: np.ndarray, elevation: np.ndarray, el_step: float, az_step: float, gap: float
) -> np.ndarray:
    """Return closed bins in runs of at most gap (rad) between open ones: rings, near the axis."""
    out = np.zeros(closed.shape, dtype=bool)
    if gap <= 0.0:
        return out
    for col in range(closed.shape[1]):  # one run per pair of open bins: the edges stay
        out[:, col] = _short_runs(closed[:, col], el_step, gap, wrap=False)
    for row in np.flatnonzero(az_step * np.cos(elevation) <= gap / 4.0):
        width = az_step * math.cos(elevation[row])
        out[row] |= _short_runs(closed[row], width, gap, wrap=True)
    return out


def _short_runs(closed: np.ndarray, step: float, gap: float, wrap: bool) -> np.ndarray:
    """Return the closed entries in runs of at most gap / step entries between open ones."""
    out = np.zeros(len(closed), dtype=bool)
    if closed.all() or not closed.any():
        return out
    shift = int(np.argmin(closed)) if wrap else 0  # start on an open entry: no run wraps
    line = np.roll(closed, -shift)
    edges = np.flatnonzero(np.diff(np.r_[0, line.astype(np.int8), 0]))
    for start, end in zip(edges[0::2], edges[1::2]):  # [start, end) closed
        inside = wrap or (start > 0 and end < len(line))  # open on both sides
        if inside and (end - start) * step <= gap + 1e-9:
            out[(np.arange(start, end) + shift) % len(line)] = True
    return out


def small_regions(closed: np.ndarray, min_size: int) -> np.ndarray:
    """Return the closed bins in 8-connected regions (azimuth wraps) of fewer than min_size."""
    rows, cols = closed.shape
    label = np.full(closed.shape, -1)
    out = np.zeros(closed.shape, dtype=bool)
    for start in zip(*np.nonzero(closed)):
        if label[start] >= 0:
            continue
        label[start] = 0
        region, stack = [start], [start]
        while stack:
            r, c = stack.pop()
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    n = (r + dr, (c + dc) % cols)
                    if 0 <= n[0] < rows and closed[n] and label[n] < 0:
                        label[n] = 0
                        region.append(n)
                        stack.append(n)
        if len(region) < min_size:
            out[tuple(np.array(region).T)] = True
    return out
