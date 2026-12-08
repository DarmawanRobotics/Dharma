"""read_xyz: the zero-copy reader of packed float32 clouds against the general one, bit for bit."""

from __future__ import annotations

import array

import numpy as np
import pytest
from sensor_msgs.msg import PointCloud2, PointField

from dharma_utils.math import default_rng
from dharma_utils.ros import pointcloud
from dharma_utils.ros.pointcloud import read_xyz


def reference(msg: PointCloud2, drop_zero: bool) -> np.ndarray:
    """read_xyz and the PointCloud2 input's zero filter as they were: copies of every layout."""
    fields = {f.name: f for f in msg.fields}
    scalar = np.dtype({7: np.float32, 8: np.float64}[fields['x'].datatype])
    scalar = scalar.newbyteorder('>' if msg.is_bigendian else '<')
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
    xyz = np.column_stack((cloud['x'], cloud['y'], cloud['z'])).astype(np.float32)
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    return xyz[(xyz != 0.0).any(axis=1)] if drop_zero else xyz


def points(n: int = 2000, seed: int = 4) -> np.ndarray:
    """Random points with NaN, inf, all-zero (also -0.0) and partly zero ones among them."""
    rng = default_rng(seed)
    xyz = rng.normal(0.0, 10.0, (n, 3))
    xyz[::7, 0] = np.nan
    xyz[3::11, 1] = np.inf
    xyz[5::13, 2] = -np.inf
    xyz[1::9] = 0.0
    xyz[2::17] = (-0.0, 0.0, -0.0)
    xyz[4::19] = (0.0, 0.0, 1.5)  # on the sensor's z axis: kept
    return xyz


def cloud(xyz, step=26, height=1, pad=0, big=False, offsets=(0, 4, 8), kind=PointField.FLOAT32):
    """A PointCloud2 of xyz: step-byte points with other bytes random, pad bytes after each row."""
    n, size = len(xyz), 4 if kind == PointField.FLOAT32 else 8
    width = n // height
    scalar = np.dtype(f'f{size}').newbyteorder('>' if big else '<')
    rng = default_rng(5)
    data = rng.integers(0, 256, (n, step), dtype=np.uint8)
    for i, offset in enumerate(offsets):
        data[:, offset : offset + size] = xyz[:, i].astype(scalar).view(np.uint8).reshape(n, size)
    rows = data.reshape(height, width * step)
    rows = np.hstack((rows, rng.integers(0, 256, (height, pad), dtype=np.uint8)))
    msg = PointCloud2(height=height, width=width, point_step=step, is_bigendian=big)
    msg.row_step = width * step + pad
    msg.fields = [
        PointField(name=name, offset=offset, datatype=kind, count=1)
        for name, offset in zip('xyz', offsets)
    ]
    msg.data = array.array('B', rows.tobytes())
    return msg


def packed(msg: PointCloud2) -> bool:
    return pointcloud._packed_xyz(msg, {f.name: f for f in msg.fields})


@pytest.mark.parametrize('drop_zero', [False, True])
@pytest.mark.parametrize(('height', 'pad'), [(1, 0), (1, 6), (2, 0), (2, 6)])
@pytest.mark.parametrize('step', [26, 16])
def test_read_xyz_is_the_general_reader_bit_for_bit(step, height, pad, drop_zero):
    msg = cloud(points(), step, height, pad)
    assert packed(msg) == (height == 1 or pad == 0)  # padded rows: the general reader
    got, want = read_xyz(msg, drop_zero=drop_zero), reference(msg, drop_zero)
    assert got.dtype == np.float32 and got.shape == want.shape and got.flags.c_contiguous
    assert got.tobytes() == want.tobytes()
    zero = (got == 0.0).all(axis=1)
    assert np.isfinite(got).all() and zero.any() != drop_zero


def test_the_robot_cloud_is_read_without_copying_the_message():
    """/LIDAR/POINTS of the S10: height 1, 91140 points of 26 bytes, x, y, z at 0, 4, 8."""
    msg = cloud(points(91140, seed=8), step=26)
    assert packed(msg)
    view = pointcloud._xyz_view(msg.data, msg.width, msg.point_step)
    assert np.shares_memory(view, np.frombuffer(msg.data, dtype=np.uint8))
    got = read_xyz(msg, drop_zero=True)
    assert got.tobytes() == reference(msg, True).tobytes()
    assert not np.shares_memory(got, np.frombuffer(msg.data, dtype=np.uint8))


@pytest.mark.parametrize(
    'layout',
    [
        {'big': True},
        {'kind': PointField.FLOAT64, 'step': 32, 'offsets': (0, 8, 16)},
        {'offsets': (4, 0, 8)},
        {'offsets': (0, 4, 12)},
    ],
    ids=['big_endian', 'float64', 'y_first', 'z_apart'],
)
@pytest.mark.parametrize('drop_zero', [False, True])
def test_other_layouts_take_the_general_reader(layout, drop_zero):
    xyz = points(600, seed=6)
    msg = cloud(xyz, **layout)
    assert not packed(msg)
    got = read_xyz(msg, drop_zero=drop_zero)
    assert got.tobytes() == reference(msg, drop_zero).tobytes()
    finite = xyz[np.isfinite(xyz).all(axis=1)].astype(np.float32)
    want = finite[(finite != 0.0).any(axis=1)] if drop_zero else finite
    assert np.array_equal(got, want)  # the values, whatever the byte order or width


def test_a_short_packed_cloud_is_refused():
    msg = cloud(points(100), step=26)
    msg.data = msg.data[:-1]
    with pytest.raises(pointcloud.CloudError):
        read_xyz(msg)
