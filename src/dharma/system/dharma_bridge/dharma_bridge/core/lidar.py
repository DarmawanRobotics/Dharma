"""The lidar scan the app draws: a few points of a cloud as int16 x, y, z in cm, base frame."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

XYZ = ('x', 'y', 'z')
FLOAT32, FLOAT64 = 7, 8  # sensor_msgs/PointField datatypes that x, y and z may have
SCALARS = {FLOAT32: 'f4', FLOAT64: 'f8'}
OVERSAMPLE = 4  # candidates read per point kept: room for the ones left out
NEAR_M = 0.05  # this close to the lidar is no return (drivers that send zeros for none)
INT16 = (-32768, 32767)


class CloudError(ValueError):
    """The cloud has no x, y and z this module can read."""


@dataclass(frozen=True)
class Cloud:
    """A sensor_msgs/PointCloud2 as plain values; data is the message's buffer, not a copy."""

    data: object
    width: int
    height: int
    point_step: int
    row_step: int
    fields: dict = field(default_factory=dict)  # name -> (offset, datatype)
    big_endian: bool = False


def xyz_view(cloud: Cloud) -> np.ndarray:
    """Return the points as a (height, width) view of x, y, z over the buffer; raise CloudError."""
    if not all(name in cloud.fields for name in XYZ):
        raise CloudError('the cloud has no x, y and z fields')
    kinds = {cloud.fields[name][1] for name in XYZ}
    kind = kinds.pop() if len(kinds) == 1 else None
    if kind not in SCALARS:
        raise CloudError('x, y and z are not all float32 or all float64')
    scalar = np.dtype(SCALARS[kind]).newbyteorder('>' if cloud.big_endian else '<')
    offsets = [int(cloud.fields[name][0]) for name in XYZ]
    width, height, step, row = cloud.width, cloud.height, cloud.point_step, cloud.row_step
    if min(offsets) < 0 or max(offsets) + scalar.itemsize > step:
        raise CloudError('x, y or z lies outside the point')
    point = np.dtype(
        {'names': list(XYZ), 'formats': [scalar] * 3, 'offsets': offsets, 'itemsize': step}
    )
    if not width or not height:
        return np.empty((height, width), dtype=point)
    buffer = np.frombuffer(cloud.data, dtype=np.uint8)
    if row < width * step or buffer.size < row * (height - 1) + width * step:
        raise CloudError(f'{buffer.size} bytes for {width} x {height} points of {step}')
    return np.ndarray((height, width), dtype=point, buffer=buffer, strides=(row, step))


def spread(count: int, keep: int) -> np.ndarray:
    """Return at most keep indexes spread evenly over range(count), first and last kept."""
    if count <= keep:
        return np.arange(count, dtype=np.int64)
    if keep <= 1:
        return np.zeros(max(keep, 0), dtype=np.int64)
    return np.arange(keep, dtype=np.int64) * (count - 1) // (keep - 1)


def candidates(points: np.ndarray, keep: int, range_m: float) -> np.ndarray:
    """Return the finite points within range_m of the lidar among keep * OVERSAMPLE, (n, 3)."""
    rows, cols = np.divmod(spread(points.size, keep * OVERSAMPLE), max(points.shape[1], 1))
    chosen = points[rows, cols]  # only the candidates are read from the buffer
    xyz = np.stack([chosen[name].astype(np.float64) for name in XYZ], axis=1)
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    with np.errstate(over='ignore'):
        distance2 = np.einsum('ij,ij->i', xyz, xyz)
    return xyz[(distance2 > NEAR_M**2) & (distance2 <= range_m**2)]


def pick(points: np.ndarray, keep: int, range_m: float) -> np.ndarray:
    """Return at most keep finite points within range_m of the lidar, spread evenly, (n, 3)."""
    xyz = candidates(points, keep, range_m)
    return xyz[spread(len(xyz), keep)]


def scan_payload(xyz: np.ndarray) -> bytes:
    """Return the app's lidar scan: int16 x, y, z in centimetres per point, little-endian."""
    centimetres = np.clip(np.rint(np.asarray(xyz, dtype=np.float64) * 100.0), *INT16)
    return centimetres.astype('<i2').tobytes()


def scan(cloud: Cloud, mount: np.ndarray | None, keep: int, range_m: float, body=None) -> bytes:
    """Return the scan of a cloud; mount is base <- lidar (4 x 4), None when they are one."""
    # body(xy) is True for base frame points on the robot itself (its footprint grown by a
    # margin: wheels, legs, LiDAR guards): left out, so the app draws the surroundings only
    xyz = candidates(xyz_view(cloud), keep, range_m)
    if mount is not None:
        matrix = np.asarray(mount, dtype=np.float64)
        xyz = xyz @ matrix[:3, :3].T + matrix[:3, 3]
    if body is not None and len(xyz):
        xyz = xyz[~np.asarray(body(xyz[:, :2]), dtype=bool)]
    return scan_payload(xyz[spread(len(xyz), keep)])
