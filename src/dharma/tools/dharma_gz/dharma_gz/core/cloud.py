"""Gazebo LiDAR clouds into the S10's own cloud: the two heads merged in lidar_link (pure)."""

from __future__ import annotations

import math

import numpy as np

# PointField datatypes (sensor_msgs/PointField)
UINT16, FLOAT32, FLOAT64 = 4, 7, 8
_NUMPY = {1: np.int8, 2: np.uint8, 3: np.int16, 4: np.uint16, 5: np.int32, 6: np.uint32,
          7: np.float32, 8: np.float64}  # fmt: skip

# What the vendor's rslidar publishes on /LIDAR/POINTS (read on the robot, 2026-12-11): 26 bytes,
# the time of every point absolute (s, float64), dense (no NaN)
VENDOR_FIELDS = (
    ('x', 0, FLOAT32),
    ('y', 4, FLOAT32),
    ('z', 8, FLOAT32),
    ('intensity', 12, FLOAT32),
    ('ring', 16, UINT16),
    ('timestamp', 18, FLOAT64),
)
VENDOR_STEP = 26
VENDOR_DTYPE = np.dtype(
    {
        'names': [f[0] for f in VENDOR_FIELDS],
        'formats': [_NUMPY[f[2]] for f in VENDOR_FIELDS],
        'offsets': [f[1] for f in VENDOR_FIELDS],
        'itemsize': VENDOR_STEP,
    }
)


def field_dtype(fields, point_step: int) -> np.dtype:
    """Return a numpy dtype for PointField-like (name, offset, datatype) triples."""
    known = [(n, o, d) for n, o, d in fields if d in _NUMPY]
    return np.dtype(
        {
            'names': [n for n, _, _ in known],
            'formats': [_NUMPY[d] for _, _, d in known],
            'offsets': [o for _, o, _ in known],
            'itemsize': point_step,
        }
    )


def read_points(data: bytes, fields, point_step: int):
    """Return (xyz (N, 3) float64, intensity (N,), ring (N,)) of the finite points of a cloud."""
    raw = np.frombuffer(data, dtype=field_dtype(fields, point_step))
    xyz = np.column_stack((raw['x'], raw['y'], raw['z'])).astype(np.float64)
    names = raw.dtype.names
    intensity = raw['intensity'].astype(np.float32) if 'intensity' in names else np.zeros(len(raw))
    ring = raw['ring'].astype(np.uint16) if 'ring' in names else np.zeros(len(raw), np.uint16)
    ok = np.isfinite(xyz).all(axis=1)
    return xyz[ok], intensity[ok], ring[ok]


def mount(x: float, y: float, z: float, pitch: float) -> np.ndarray:
    """Return the 4x4 base <- sensor transform of a head pitched about y (its axis along +-x)."""
    c, s = math.cos(pitch), math.sin(pitch)
    m = np.eye(4)
    m[:3, :3] = [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
    m[:3, 3] = (x, y, z)
    return m


def to_base(xyz: np.ndarray, base_sensor: np.ndarray) -> np.ndarray:
    """Return (N, 3) sensor points in the base frame."""
    return xyz @ base_sensor[:3, :3].T + base_sensor[:3, 3]


def pack_vendor(xyz: np.ndarray, intensity, ring, stamp: float) -> bytes:
    """Return the vendor's 26-byte points: every point at the cloud's stamp (a global shutter)."""
    out = np.zeros(len(xyz), dtype=VENDOR_DTYPE)
    out['x'], out['y'], out['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    out['intensity'], out['ring'], out['timestamp'] = intensity, ring, stamp
    return out.tobytes()
