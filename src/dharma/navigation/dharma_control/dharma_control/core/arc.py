"""Combined motion: the footprint along the commanded arc until the robot stands still."""

from __future__ import annotations

import math

import numpy as np

from dharma_control.core.command import Command
from dharma_utils.robot import Footprint, Limits
from dharma_utils.safety import ALLOWANCE_M, arc_poses

EPS = 1e-9
SETTLE_STEPS = 6  # bisection steps of a straight extension's scale (1/64 of it)


def box_distances(
    footprint: Footprint, half_width: float, points: np.ndarray, poses: np.ndarray
) -> np.ndarray:
    """Return (K, N) distances from the box (front, rear, half_width) at each pose (0: inside)."""
    c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    dx = points[None, :, 0] - poses[:, 0, None]
    dy = points[None, :, 1] - poses[:, 1, None]
    bx, by = c * dx + s * dy, -s * dx + c * dy
    ex = np.maximum(np.maximum(bx - footprint.front, -footprint.rear - bx), 0.0)
    ey = np.maximum(np.abs(by) - half_width, 0.0)
    return np.hypot(ex, ey)


class ArcCheck:
    """Largest scale of a translation + rotation command whose stopping arc stays clear."""

    def __init__(
        self,
        footprint: Footprint,
        limits: Limits,
        lateral_margin: float,
        step_m: float = 0.03,
        max_poses: int = 60,
        allowance_m: float = ALLOWANCE_M,
        straight: bool = False,
    ):
        self.footprint = footprint
        self.limits = limits
        self.lateral_margin = lateral_margin
        self.step_m = step_m
        self.max_poses = max_poses
        self.allowance_m = allowance_m
        self.straight = straight  # the extension beyond the stop runs straight on (arc_extension)

    def braking_time(self, cmd: Command) -> float:
        """Time (s) to brake both axes to standstill in proportion."""
        lim = self.limits
        return max(cmd.speed / lim.max_decel, abs(cmd.wz) / lim.max_yaw_accel)

    def scale(self, cmd: Command, points: np.ndarray, margin: float, yaw_margin: float) -> float:
        """Return the scale (0..1) for cmd; 1 for a pure translation or rotation."""
        v, w = cmd.speed, abs(cmd.wz)
        if v <= EPS or w <= EPS:
            return 1.0
        t_r, t_b = self.limits.reaction_time, self.braking_time(cmd)
        extension = min(margin / v, yaw_margin / w)
        u_stop = t_r + 0.5 * t_b
        u_end = u_stop + extension
        p = self._nearby(points, (v + w * self.footprint.reach_radius) * u_end)
        if p.size == 0:
            return 1.0
        u_clear = self._clear_until(cmd, p, u_stop, u_end)
        if u_clear >= u_end:
            return 1.0
        room = u_clear - extension
        if room <= 0.0:
            return 0.0
        scale = min(1.0, (-t_r + math.sqrt(t_r * t_r + 2.0 * t_b * room)) / t_b)
        return self._settled(cmd, p, margin, yaw_margin, scale) if self.straight else scale

    def fits(self, cmd: Command, points: np.ndarray, margin: float, yaw_margin: float) -> bool:
        """Return True when the stopping arc of a moving, turning cmd with its gap is clear."""
        u_stop = self.limits.reaction_time + 0.5 * self.braking_time(cmd)
        u_end = u_stop + min(margin / cmd.speed, yaw_margin / abs(cmd.wz))
        return self._clear_until(cmd, points, u_stop, u_end) >= u_end

    def _settled(self, cmd: Command, points, margin: float, yaw_margin: float, scale: float):
        """Return scale, lowered by bisection until the scaled command itself fits."""
        # straight on, the gap of the slower command starts at an earlier heading than the one
        # checked above, so the closed form can leave that gap touching: check the result
        return settled(lambda c: self.fits(c, points, margin, yaw_margin), cmd, scale)

    def poses(self, cmd: Command, us: np.ndarray, u_stop: float) -> np.ndarray:
        """Return (K, 3) checked poses: the arc, beyond u_stop straight on when straight."""
        if not self.straight:
            return arc_poses(cmd, us)
        # the gap and the person allowance beyond the stop are no robot motion: following the
        # arc there swings the box into the walls beside a turning robot
        poses = arc_poses(cmd, np.minimum(us, u_stop))
        beyond = np.maximum(np.asarray(us, dtype=float) - u_stop, 0.0)
        c, s = np.cos(poses[:, 2]), np.sin(poses[:, 2])
        poses[:, 0] += (c * cmd.vx - s * cmd.vy) * beyond
        poses[:, 1] += (s * cmd.vx + c * cmd.vy) * beyond
        return poses

    def _clear_until(self, cmd: Command, points: np.ndarray, u_stop: float, u_end: float) -> float:
        """Return the arc parameter of the last clear pose before the first contact."""
        reach = (cmd.speed + abs(cmd.wz) * self.footprint.reach_radius) * u_end
        count = int(min(self.max_poses, max(4, math.ceil(reach / self.step_m))))
        us = np.linspace(u_end / count, u_end, count)
        poses = self.poses(cmd, us, u_stop)
        hits = self._hits(points, poses)
        if not hits.any():
            return u_end
        first = int(np.argmax(hits))
        return float(us[first - 1]) if first > 0 else 0.0

    def _hits(self, points: np.ndarray, poses: np.ndarray) -> np.ndarray:
        """Return a (K,) mask of the poses at which the body or one of its parts touches."""
        fp = self.footprint
        hits = _box_hits(fp, self.lateral_margin, self.allowance_m, points, poses)
        c, s = np.cos(poses[:, 2]), np.sin(poses[:, 2])
        for centre, box in fp.boxes():  # a part (sensor guard): its own box at every pose
            at = poses.copy()
            at[:, 0] += c * centre[0] - s * centre[1]
            at[:, 1] += s * centre[0] + c * centre[1]
            start = np.array([[centre[0], centre[1], 0.0]])
            hits |= _box_hits(box, self.lateral_margin, self.allowance_m, points, at, start)
        return hits

    def _nearby(self, points: np.ndarray, reach: float) -> np.ndarray:
        p = np.asarray(points, dtype=float).reshape(-1, 2)
        if p.size == 0:
            return p
        radius = self.footprint.reach_radius + self.lateral_margin + reach
        return p[np.hypot(p[:, 0], p[:, 1]) <= radius]


def settled(fits, cmd: Command, scale: float) -> float:
    """Return scale, lowered by bisection until fits(cmd scaled by it) (1/64 of it; 0: none)."""
    if fits(cmd.scaled(scale)):
        return scale
    low, high = 0.0, scale
    for _ in range(SETTLE_STEPS):
        middle = 0.5 * (low + high)
        if fits(cmd.scaled(middle)):
            low = middle
        else:
            high = middle
    return low


def _box_hits(box: Footprint, lateral_margin, allowance, points, poses, start=None) -> np.ndarray:
    """Return a (K,) mask of the poses at which one box (at start now) touches a point."""
    # a point already inside the lateral band at the start may come allowance closer, no closer
    wide = box.half_width + lateral_margin
    start = np.zeros((1, 3)) if start is None else start
    beside = box_distances(box, wide, points, start)[0] <= 0.0
    hits = np.zeros(len(poses), dtype=bool)
    far = points[~beside]
    if far.size:
        hits |= np.any(box_distances(box, wide, far, poses) <= 0.0, axis=1)
    near = points[beside]
    if near.size:
        first = box_distances(box, box.half_width, near, start)[0]
        allowed = np.minimum(first, allowance) - 1e-3
        hits |= np.any(box_distances(box, box.half_width, near, poses) < allowed, axis=1)
    return hits
