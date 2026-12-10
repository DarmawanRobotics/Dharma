"""A depth camera's cloud as obstacles: range, fitted floor, cell density, confirmation."""

from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np

from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.filtering import NO_TILT, Obstacles, level, robot_mask
from dharma_perception.core.floor import Floor, fit_floor
from dharma_utils.math import transform_points, wrap_angles
from dharma_utils.robot import RobotProfile

MIN_RANGE = 0.05  # m: closer points are invalid (an ordered cloud marks holes with zeros)
CONFIRM_MAX_GAP_SEC = 0.5  # an older previous cloud confirms nothing (the motion is unknown)
GRID_MARGIN = 1.0  # m beyond range_max around base_link: the camera's offset from it


def dense(xy: np.ndarray, cell: float, min_points: int) -> np.ndarray:
    """Return True for the points in a cell (edge cell, m) holding at least min_points points."""
    xy = np.asarray(xy, dtype=float).reshape(-1, 2)
    if min_points <= 1 or not len(xy):
        return np.ones(len(xy), dtype=bool)
    keys = np.floor(xy / cell).astype(np.int64)
    _, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    return counts[inverse.reshape(-1)] >= min_points


@dataclass(frozen=True)
class View:
    """Where one cloud saw: azimuths and distances from the camera (level base frame)."""

    x: float
    y: float
    heading: float  # rad, mean azimuth of the points
    low: float  # rad, azimuth span around heading
    high: float
    near: float  # m, horizontal distance span from the camera
    far: float

    @staticmethod
    def of(xy: np.ndarray, origin) -> View | None:
        """Return the view of (N, 2) points seen from origin (x, y); None for no points."""
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        if not len(xy):
            return None
        dx, dy = xy[:, 0] - origin[0], xy[:, 1] - origin[1]
        azimuth = np.arctan2(dy, dx)
        heading = math.atan2(float(np.sin(azimuth).mean()), float(np.cos(azimuth).mean()))
        rel = wrap_angles(azimuth - heading)
        r = np.hypot(dx, dy)
        low, high, near, far = float(rel.min()), float(rel.max()), float(r.min()), float(r.max())
        return View(float(origin[0]), float(origin[1]), heading, low, high, near, far)

    def contains(self, xy: np.ndarray) -> np.ndarray:
        """Return True for the (N, 2) points inside the view."""
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        dx, dy = xy[:, 0] - self.x, xy[:, 1] - self.y
        rel = wrap_angles(np.arctan2(dy, dx) - self.heading)
        r = np.hypot(dx, dy)
        return (rel >= self.low) & (rel <= self.high) & (r >= self.near) & (r <= self.far)


@dataclass(frozen=True)
class DepthCloud:
    """One depth cloud as obstacles (level base frame), or why it is not usable (reason)."""

    obstacles: Obstacles = field(default_factory=Obstacles.empty)
    points: int = 0  # off the robot body, within range_max
    floor: Floor = field(default_factory=Floor)
    reason: str = ''
    view: View | None = None

    @staticmethod
    def unusable(reason: str) -> DepthCloud:
        """Return a cloud that is not merged (blind camera, missing TF, too old, malformed)."""
        return DepthCloud(reason=reason)


class CellGrid:
    """Occupied cells around base_link, grown by a radius: what confirms the next cloud."""

    def __init__(self, cell: float, half_size: float):
        self.cell = cell
        self.size = math.ceil(2.0 * half_size / cell)
        self.half = self.size * cell / 2.0

    def index(self, xy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return the (row, column) of every point and whether it lies on the grid."""
        ij = np.floor((np.asarray(xy, dtype=float).reshape(-1, 2) + self.half) / self.cell)
        inside = ((ij >= 0) & (ij < self.size)).all(axis=1)
        return ij.astype(np.int64), inside

    def grown(self, xy: np.ndarray, radius: float) -> np.ndarray:
        """Return the cells (size x size) within radius cells of a point (a box, not a disc)."""
        ij, inside = self.index(xy)
        r = math.ceil(radius / self.cell - 1e-9)
        occupied = np.zeros((self.size + 2 * r, self.size + 2 * r), dtype=np.int32)
        occupied[ij[inside, 0] + r, ij[inside, 1] + r] = 1
        total = np.zeros((occupied.shape[0] + 1, occupied.shape[1] + 1), dtype=np.int32)
        total[1:, 1:] = occupied.cumsum(axis=0).cumsum(axis=1)
        w = 2 * r + 1
        return (total[w:, w:] - total[:-w, w:] - total[w:, :-w] + total[:-w, :-w]) > 0

    def contains(self, grown: np.ndarray, xy: np.ndarray) -> np.ndarray:
        """Return True for the points on a grown cell."""
        ij, inside = self.index(xy)
        out = np.zeros(len(ij), dtype=bool)
        out[inside] = grown[ij[inside, 0], ij[inside, 1]]
        return out


class DepthFilter:
    """Turn depth camera clouds, one after the other, into obstacle points (pure, no ROS)."""

    def __init__(self, config: PerceptionConfig, robot: RobotProfile):
        self.config = config
        self.robot = robot
        d = config.depth
        self.grid = CellGrid(d.cell_size, d.range_max + d.confirm_radius + GRID_MARGIN)
        self._previous: tuple[float, np.ndarray] | None = None  # (stamp, its grown cells)

    def reset(self):
        """Forget the previous cloud: the next one confirms nothing."""
        self._previous = None

    def process(
        self,
        xyz: np.ndarray,
        sensor_to_base: np.ndarray,
        tilt: np.ndarray | None,
        stamp: float = 0.0,
    ) -> DepthCloud:
        """Return the obstacles of one cloud (camera frame); tilt: base roll/pitch, stamp: s."""
        d, f = self.config.depth, self.config.filter
        xyz = np.asarray(xyz, dtype=float).reshape(-1, 3)
        squared = np.einsum('ij,ij->i', xyz, xyz)
        xyz = xyz[(squared >= MIN_RANGE**2) & (squared <= d.range_max**2)]
        base = transform_points(sensor_to_base, xyz)
        base = base[~robot_mask(base, self.robot, f)]
        if len(base) < d.min_points:
            self.reset()
            return DepthCloud.unusable(f'camera blind: {len(base)} points (min {d.min_points})')
        if f.level_source == 'tf' and tilt is None:
            self.reset()
            return DepthCloud.unusable(NO_TILT)
        leveled = level(base, tilt)
        xy, height = leveled[:, :2], leveled[:, 2] + self.robot.base_height
        view = View.of(xy, level(sensor_to_base[:3, 3], tilt)[0, :2])
        floor = Floor(note='floor_fit off')
        if d.floor_fit:
            floor = fit_floor(xy, height, math.radians(d.floor_max_tilt_deg), d.floor_max_offset)
            height = height - floor.height(xy)
        keep = (height >= f.height_min) & (height <= f.height_max)
        xy, height = xy[keep], height[keep]
        keep = dense(xy, d.cell_size, d.cell_points)
        xy, height = xy[keep], height[keep]
        keep = self._confirmed(xy, stamp)
        return DepthCloud(Obstacles(xy[keep], height[keep]), len(base), floor, view=view)

    def _confirmed(self, xy: np.ndarray, stamp: float) -> np.ndarray:
        """Return True for the points near an obstacle cell of the previous cloud; keep these."""
        radius = self.config.depth.confirm_radius
        if radius <= 0.0:
            return np.ones(len(xy), dtype=bool)
        previous, self._previous = self._previous, (stamp, self.grid.grown(xy, radius))
        if previous is None or not 0.0 < stamp - previous[0] <= CONFIRM_MAX_GAP_SEC:
            return np.zeros(len(xy), dtype=bool)
        return self.grid.contains(previous[1], xy)
