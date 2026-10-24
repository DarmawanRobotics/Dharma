"""
Livox Mid-360 model: rings over the vertical field of view, cast from the mount height.

A ray at elevation e leaves the sensor h = base_height + mount z above the floor. At the
horizontal distance d of an object it is at height h + d tan(e): the object returns it when
that height lies between the floor and the object top. Rays pointing down that miss everything
closer hit the floor at d = h / tan(-e). Returns closer than range_min or beyond range_max are
lost, as are a random point_dropout fraction; range noise is Gaussian along the ray.
"""

from __future__ import annotations

import math

import numpy as np

from dharma_sim.core.config import LidarConfig
from dharma_sim.core.world import World, ray_distances
from dharma_utils.math import Pose2D


class LidarModel:
    """Ray-cast scans of a world in the sensor frame (x forward, z up, level with base_link)."""

    def __init__(self, config: LidarConfig, base_height: float, rng: np.random.Generator):
        self.config = config
        self.rng = rng
        self.mount = Pose2D(config.mount_xyz[0], config.mount_xyz[1], 0.0)
        self.height = base_height + config.mount_xyz[2]  # sensor above the floor
        self.azimuths = np.linspace(-math.pi, math.pi, config.azimuth_rays, endpoint=False)
        self.elevations = np.radians(
            np.linspace(config.fov_min_deg, config.fov_max_deg, config.rings)
        )

    def horizontal_ranges(self, world: World, pose: Pose2D, extra=None) -> np.ndarray:
        """Return (rings, azimuths) horizontal distances to the first return (inf: none)."""
        origin = pose @ self.mount
        dist, heights = ray_distances(world, origin.x, origin.y, origin.yaw + self.azimuths, extra)
        tan_e = np.tan(self.elevations)[:, None, None]
        with np.errstate(invalid='ignore'):
            z = self.height + dist[None, :, :] * tan_e
            visible = np.isfinite(dist)[None] & (z >= 0.0) & (z <= heights[None, None, :])
        nearest = np.where(visible, dist[None], np.inf)
        horizontal = (
            nearest.min(axis=2) if nearest.shape[2] else np.full(nearest.shape[:2], np.inf)
        )
        if self.config.floor_returns:
            down = np.tan(self.elevations) < 0.0
            floor = np.full(len(self.elevations), np.inf)
            floor[down] = self.height / -np.tan(self.elevations[down])
            horizontal = np.minimum(horizontal, floor[:, None])
        return horizontal

    def scan(self, world: World, pose: Pose2D, extra=None) -> np.ndarray:
        """Return the (N, 3) float32 points of one scan in the sensor frame."""
        cfg = self.config
        horizontal = self.horizontal_ranges(world, pose, extra)
        cos_e = np.cos(self.elevations)[:, None]
        ranges = horizontal / cos_e
        if cfg.noise_m > 0.0:
            ranges = ranges + self.rng.normal(0.0, cfg.noise_m, ranges.shape)
        keep = np.isfinite(ranges) & (ranges >= cfg.range_min) & (ranges <= cfg.range_max)
        if cfg.point_dropout > 0.0:
            keep &= self.rng.random(ranges.shape) >= cfg.point_dropout
        rings, rays = np.nonzero(keep)
        r = ranges[rings, rays]
        e, a = self.elevations[rings], self.azimuths[rays]
        points = np.column_stack(
            (r * np.cos(e) * np.cos(a), r * np.cos(e) * np.sin(a), r * np.sin(e))
        )
        return points.astype(np.float32)
