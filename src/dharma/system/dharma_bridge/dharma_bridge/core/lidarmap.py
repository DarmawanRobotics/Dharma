"""The lidar map the app draws: registered clouds kept as voxels in the odometry frame."""

# Each voxel is one int64 key (21 bits per axis), the map a sorted array of keys: adding a
# cloud is one np.unique and one np.union1d, no Python loop per point. The map keeps the voxels
# nearest the robot (radius_m, then max_points) in the odom frame; it is sent in the map frame,
# map <- odom taken when it is sent, so a new map -> odom (localization, a dock) moves the map
# with the pose and never tears it.

from __future__ import annotations

import numpy as np

from dharma_bridge.core.lidar import XYZ, spread

BITS = 21
OFFSET = 1 << (BITS - 1)  # voxel indexes -2^20 .. 2^20 - 1 on each axis
MASK = (1 << BITS) - 1
MAX_CLOUD = 30000  # points of one cloud read at most, spread evenly over it
INT16_M = 327.67  # farther from the map origin: not sent (int16 centimetres)


def pack(index: np.ndarray) -> np.ndarray:
    """Return one int64 key per (n, 3) voxel index."""
    i = (np.asarray(index, dtype=np.int64) + OFFSET) & MASK
    return (i[:, 0] << (2 * BITS)) | (i[:, 1] << BITS) | i[:, 2]


def unpack(keys: np.ndarray) -> np.ndarray:
    """Return the (n, 3) voxel indexes of keys."""
    k = np.asarray(keys, dtype=np.int64)
    return np.stack(((k >> (2 * BITS)) & MASK, (k >> BITS) & MASK, k & MASK), axis=1) - OFFSET


def cloud_points(points: np.ndarray) -> np.ndarray:
    """Return the finite points of an xyz view as (n, 3) float64, at most MAX_CLOUD of them."""
    flat = points.reshape(-1)
    flat = flat[spread(flat.size, MAX_CLOUD)]
    xyz = np.stack([flat[name].astype(np.float64) for name in XYZ], axis=1)
    return xyz[np.isfinite(xyz).all(axis=1)]


def transformed(xyz: np.ndarray, matrix) -> np.ndarray:
    """Return (n, 3) points moved by a 4 x 4 transform."""
    m = np.asarray(matrix, dtype=np.float64)
    return xyz @ m[:3, :3].T + m[:3, 3]


class VoxelMap:
    """A bounded set of occupied voxels around the robot, in the odometry frame."""

    def __init__(self, voxel_m: float, max_points: int, radius_m: float):
        self.voxel, self.max_points, self.radius = float(voxel_m), int(max_points), radius_m
        self.keys = np.empty(0, dtype=np.int64)

    def __len__(self) -> int:
        return int(self.keys.size)

    def clear(self):
        """Forget every voxel (the odometry restarted: its frame is a new one)."""
        self.keys = np.empty(0, dtype=np.int64)

    def add(self, xyz: np.ndarray, robot, band: tuple):
        """Add (n, 3) odom points between band (z low, z high); keep those nearest robot (x, y)."""
        p = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
        p = p[(p[:, 2] >= band[0]) & (p[:, 2] <= band[1])]
        index = np.floor(p / self.voxel)
        index = index[(np.abs(index) < OFFSET - 1).all(axis=1)]
        if len(index):
            self.keys = np.union1d(self.keys, pack(index.astype(np.int64)))
        self.trim(robot)

    def trim(self, robot):
        """Drop the voxels farther than radius from robot (x, y), then all but the nearest."""
        if not self.keys.size:
            return
        centres = self.points()
        d2 = (centres[:, 0] - robot[0]) ** 2 + (centres[:, 1] - robot[1]) ** 2
        near = d2 <= self.radius**2
        keys, d2 = self.keys[near], d2[near]
        if keys.size > self.max_points:
            keys = np.sort(keys[np.argpartition(d2, self.max_points - 1)[: self.max_points]])
        self.keys = keys

    def points(self) -> np.ndarray:
        """Return the voxel centres, (n, 3) in metres."""
        return (unpack(self.keys) + 0.5) * self.voxel


def map_payload(xyz: np.ndarray) -> bytes:
    """Return the app's lidar map: int16 x, y, z in cm, little-endian; too far: left out."""
    p = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
    p = p[(np.abs(p) < INT16_M).all(axis=1)]
    return np.rint(p * 100.0).astype('<i2').tobytes()
