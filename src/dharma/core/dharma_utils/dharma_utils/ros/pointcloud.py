"""PointCloud2 <-> numpy, validated: a malformed cloud raises CloudError instead of crashing."""

from __future__ import annotations

import array

import numpy as np
from sensor_msgs.msg import PointCloud2, PointField

_DTYPES = {PointField.FLOAT32: np.float32, PointField.FLOAT64: np.float64}


class CloudError(ValueError):
    """The message is not a usable xyz cloud."""


def read_xyz(msg: PointCloud2, drop_zero: bool = False) -> np.ndarray:
    """Return the finite points of a PointCloud2 as (N, 3) float32 (drop_zero: no 0, 0, 0)."""
    fields = {f.name: f for f in msg.fields}
    if not all(k in fields for k in 'xyz'):
        raise CloudError('cloud has no x, y, z fields')
    kinds = {fields[k].datatype for k in 'xyz'}
    if len(kinds) != 1 or next(iter(kinds)) not in _DTYPES:
        raise CloudError(f'unsupported x, y, z datatype {sorted(kinds)}')
    scalar = np.dtype(_DTYPES[kinds.pop()]).newbyteorder('>' if msg.is_bigendian else '<')
    n, step, row = msg.width * msg.height, msg.point_step, msg.row_step
    if n == 0:
        return np.empty((0, 3), dtype=np.float32)
    if any(fields[k].offset + scalar.itemsize > step for k in 'xyz'):
        raise CloudError('x, y or z lies outside the point')
    if row < msg.width * step or len(msg.data) < row * (msg.height - 1) + msg.width * step:
        raise CloudError(f'cloud data too short: {len(msg.data)} bytes for {n} points')
    if _packed_xyz(msg, fields):
        xyz = _xyz_view(msg.data, n, step)  # no copy of the message data
    else:
        xyz = _xyz_gathered(msg, fields, scalar)
    keep = np.isfinite(xyz).all(axis=1)
    if drop_zero:
        keep &= (xyz != 0.0).any(axis=1)
    return xyz[keep].astype(np.float32, copy=False)  # the one copy of the points


def _packed_xyz(msg: PointCloud2, fields: dict) -> bool:
    """Return True for little-endian float32 x, y, z at 0, 4, 8 with no gap between rows."""
    layout = tuple((fields[k].datatype, fields[k].offset) for k in 'xyz')
    float32 = PointField.FLOAT32
    return (
        layout == ((float32, 0), (float32, 4), (float32, 8))
        and not msg.is_bigendian
        and (msg.height == 1 or msg.row_step == msg.width * msg.point_step)
    )


def _xyz_view(data, n: int, step: int) -> np.ndarray:
    """Return the first 12 bytes of n points step bytes apart as an (n, 3) float32 view."""
    raw = np.frombuffer(data, dtype=np.uint8)
    return np.ndarray((n, 3), dtype='<f4', buffer=raw, strides=(step, 4))


def _xyz_gathered(msg: PointCloud2, fields: dict, scalar: np.dtype) -> np.ndarray:
    """Return x, y, z of any layout as an (N, 3) float32 copy (row padding left out)."""
    n, step, row = msg.width * msg.height, msg.point_step, msg.row_step
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if row != msg.width * step:
        raw = np.concatenate(
            [raw[i * row : i * row + msg.width * step] for i in range(msg.height)]
        )
    point = np.dtype(
        {
            'names': ['x', 'y', 'z'],
            'formats': [scalar] * 3,
            'offsets': [fields[k].offset for k in 'xyz'],
            'itemsize': step,
        }
    )
    cloud = np.frombuffer(raw[: n * step].tobytes(), dtype=point, count=n)
    return np.column_stack((cloud['x'], cloud['y'], cloud['z'])).astype(np.float32)


def xyz_cloud(header, points: np.ndarray) -> PointCloud2:
    """Return a dense float32 xyz PointCloud2."""
    points = np.ascontiguousarray(np.asarray(points, dtype=np.float32).reshape(-1, 3))
    msg = PointCloud2()
    msg.header = header
    msg.height, msg.width = 1, len(points)
    msg.fields = [
        PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, name in enumerate('xyz')
    ]
    msg.is_bigendian = False
    msg.point_step, msg.row_step = 12, 12 * len(points)
    msg.is_dense = True
    # array('B'): the setter of Foxy and Humble checks every byte of any other value (__debug__)
    msg.data = array.array('B', points.tobytes())
    return msg
