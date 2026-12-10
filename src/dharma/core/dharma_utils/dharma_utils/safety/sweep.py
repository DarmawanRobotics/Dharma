"""Free space around a moving footprint: along a translation and around a rotation."""

# swept_clearance is the exact sweep of the footprint along any direction (the guard of the
# follower and the field of the mux). translation_clearance is the corridor of the leading edge;
# both agree for a motion along an axis.

from __future__ import annotations

from dataclasses import replace
import math

import numpy as np

from dharma_utils.robot import Footprint

ALLOWANCE_M = 0.02  # a point already inside the lateral margin may come this close, no closer
EPS = 1e-12
TURN_STEPS = np.split(np.radians(np.arange(1.0, 181.0, 1.0)), 12)  # 15 deg each


def translation_clearance(
    footprint: Footprint, ux: float, uy: float, points: np.ndarray, lateral_margin: float = 0.0
) -> float:
    """Return how far the footprint moves along (ux, uy) before touching a point."""
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    if p.size == 0:
        return math.inf
    along = p[:, 0] * ux + p[:, 1] * uy
    across = np.abs(-p[:, 0] * uy + p[:, 1] * ux)
    edge, half = _extent(footprint, ux, uy)
    ahead = (along >= edge) & (across <= half + lateral_margin)
    beside = (along > 0.0) & (along < edge) & (across <= half)
    inside = footprint.contains(p)
    candidates = along[ahead] - edge
    if np.any(beside | inside):
        candidates = np.concatenate((candidates, [0.0]))
    return float(candidates.min()) if candidates.size else math.inf


def rotation_room(
    footprint: Footprint,
    points: np.ndarray,
    direction: float,
    drift: float = 0.0,
    front: float = 0.0,
) -> float:
    """Return the angle (rad) the footprint and its parts turn toward sign(direction) freely."""
    # drift (m): a legged body wanders this far while it turns in place, so the turn is checked
    # for the footprint (and its parts) grown by drift on every side; front (m): the gap kept
    # ahead of the front edge all through the turn (the larger of it and drift there)
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    if p.size == 0:
        return math.inf
    sign = 1.0 if direction >= 0.0 else -1.0
    body = grown(footprint, max(drift, front), drift, drift)
    zero = np.zeros(2)
    room = _turn_room(p, zero, body, body.inscribed_radius, body.circumscribed_radius, sign)
    for centre, part in footprint.boxes():
        box = grown(part, drift, drift, drift)
        half = np.array([box.front, box.half_width])
        inner = float(np.hypot(*np.clip(zero, centre - half, centre + half)))
        outer = float(np.hypot(*(np.abs(centre) + half)))
        room = min(room, _turn_room(p, centre, box, inner, outer, sign))
    return room


def _turn_room(p, centre: np.ndarray, box: Footprint, inner: float, outer: float, sign: float):
    """Return the free turning angle (rad) of a box at centre for points in the ring it sweeps."""
    if np.any(box.contains(p - centre)):
        return 0.0
    r = np.hypot(p[:, 0], p[:, 1])
    ring = p[(r >= inner) & (r <= outer + 1e-9)]
    if ring.size == 0:
        return math.inf
    for steps in TURN_STEPS:  # 1 deg steps, a chunk of them at a time
        c, s = np.cos(-sign * steps)[:, None], np.sin(-sign * steps)[:, None]
        x, y = ring[None, :, 0], ring[None, :, 1]
        turned = np.stack((x * c - y * s, x * s + y * c), axis=-1).reshape(-1, 2)
        hits = box.contains(turned - centre).reshape(len(steps), -1).any(axis=1)
        if hits.any():
            return float(steps[int(np.argmax(hits))] - math.radians(1.0))
    return math.pi


def grown(footprint: Footprint, front: float, rear: float, side: float) -> Footprint:
    """Return the footprint grown by front, rear and side (m) on those edges."""
    return replace(
        footprint,
        front=footprint.front + front,
        rear=footprint.rear + rear,
        half_width=footprint.half_width + side,
    )


def _extent(footprint: Footprint, ux: float, uy: float) -> tuple[float, float]:
    """Return (distance to the leading edge, half width across) for a motion direction."""
    corners = footprint.corners()
    along = corners @ np.array([ux, uy])
    across = corners @ np.array([-uy, ux])
    return float(along.max()), float(np.abs(across).max())


def box_distance(footprint: Footprint, points: np.ndarray) -> np.ndarray:
    """Return the distance (m) of every point (robot frame) from the footprint (0: inside)."""
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    ex = np.maximum(np.maximum(p[:, 0] - footprint.front, -footprint.rear - p[:, 0]), 0.0)
    ey = np.maximum(np.abs(p[:, 1]) - footprint.half_width, 0.0)
    return np.hypot(ex, ey)


def entry_distances(
    footprint: Footprint, ux: float, uy: float, points: np.ndarray, margin
) -> np.ndarray:
    """Return how far the footprint widened across u by margin moves along u until each point."""
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    m = np.broadcast_to(np.asarray(margin, dtype=float), (len(p),))
    fp = footprint
    lead = (fp.front if ux >= 0.0 else fp.rear) * abs(ux) + fp.half_width * abs(uy)
    back = (fp.rear if ux >= 0.0 else fp.front) * abs(ux) + fp.half_width * abs(uy)
    normals = np.array([[1.0, 0.0], [-1.0, 0.0], [0.0, 1.0], [0.0, -1.0], [ux, uy], [-ux, -uy]])
    grow_x, grow_y = m * abs(uy), m * abs(ux)  # |n . e| for the across direction n = (-uy, ux)
    lead, back = np.full(len(p), lead), np.full(len(p), back)
    support = np.stack((fp.front + grow_x, fp.rear + grow_x, fp.half_width + grow_y,
                        fp.half_width + grow_y, lead, back))  # fmt: skip
    return _convex_entry(normals, support, p, ux, uy)


def rounded_entry_distances(
    footprint: Footprint, ux: float, uy: float, points: np.ndarray, radius: np.ndarray
) -> np.ndarray:
    """Return how far the footprint moves along u until each point is radius from it."""
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    r = np.broadcast_to(np.asarray(radius, dtype=float), (len(p),))
    fp, zero = footprint, np.zeros(len(p))
    normals = np.array([[1.0, 0.0], [-1.0, 0.0], [0.0, 1.0], [0.0, -1.0]])
    best = np.full(len(p), math.inf)
    for grow_x, grow_y in ((r, zero), (zero, r)):  # the footprint grown along x or along y
        support = np.stack((fp.front + grow_x, fp.rear + grow_x, fp.half_width + grow_y,
                            fp.half_width + grow_y))  # fmt: skip
        best = np.minimum(best, _convex_entry(normals, support, p, ux, uy))
    for corner in footprint.corners():  # and a disc of radius r at every corner
        q = p - corner
        b = q[:, 0] * ux + q[:, 1] * uy
        disc = b * b - (q[:, 0] ** 2 + q[:, 1] ** 2 - r * r)
        with np.errstate(invalid='ignore'):
            t = np.where((disc >= 0.0) & (b >= 0.0), b - np.sqrt(np.maximum(disc, 0.0)), math.inf)
        best = np.minimum(best, np.maximum(t, 0.0))
    return best


def _convex_entry(normals, support, p: np.ndarray, ux: float, uy: float) -> np.ndarray:
    """Return where the ray p - t u (t >= 0) enters the polygon normals . q <= support."""
    k = normals @ np.array([ux, uy])
    g = normals @ p.T - support  # (faces, N): inside a face when <= 0
    with np.errstate(divide='ignore', invalid='ignore'):
        bound = g / k[:, None]
    entering, leaving, parallel = k > EPS, k < -EPS, np.abs(k) <= EPS
    t_in = np.full(len(p), 0.0)
    if entering.any():
        t_in = np.maximum(bound[entering].max(axis=0), 0.0)
    t_out = bound[leaving].min(axis=0) if leaving.any() else np.full(len(p), math.inf)
    hit = t_in <= t_out
    if parallel.any():
        hit &= np.all(g[parallel] <= 0.0, axis=0)
    return np.where(hit, t_in, math.inf)


def swept_clearance(
    footprint: Footprint,
    ux: float,
    uy: float,
    points: np.ndarray,
    lateral_margin: float = 0.0,
    allowance: float = ALLOWANCE_M,
) -> float:
    """Return the free distance (m) of the footprint and its parts along the unit (ux, uy)."""
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    if p.size == 0:
        return math.inf
    free = _swept(footprint, ux, uy, p, lateral_margin, allowance)
    for centre, box in footprint.boxes():
        free = min(free, _swept(box, ux, uy, p - centre, lateral_margin, allowance))
    return free


def _swept(footprint: Footprint, ux, uy, p: np.ndarray, lateral_margin, allowance) -> float:
    """Return swept_clearance() of the rectangle alone."""
    start = box_distance(footprint, p)
    if np.any(start <= 0.0):
        return 0.0
    free = entry_distances(footprint, ux, uy, p, lateral_margin)
    near = free <= 0.0
    if near.any():
        approach = np.maximum(np.minimum(start[near], allowance) - 1e-3, 0.0)
        free[near] = rounded_entry_distances(footprint, ux, uy, p[near], approach)
    return float(free.min())
