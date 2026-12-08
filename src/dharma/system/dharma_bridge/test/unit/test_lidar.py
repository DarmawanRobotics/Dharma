"""The lidar scan: a cloud's buffer read in place, few points kept, int16 cm in the base frame."""

from __future__ import annotations

import array
import math
import struct

import numpy as np
import pytest

from dharma_bridge.core.lidar import (
    FLOAT32,
    FLOAT64,
    Cloud,
    CloudError,
    scan,
    scan_payload,
    spread,
    xyz_view,
)

# the S10's /LIDAR/POINTS: x, y, z float32, intensity float32, ring uint16, timestamp float64
S10_FIELDS = {'x': (0, 7), 'y': (4, 7), 'z': (8, 7), 'intensity': (12, 7), 'ring': (16, 4)}
S10_FIELDS['timestamp'] = (18, 8)
S10_POINT = np.dtype(
    {
        'names': ['x', 'y', 'z', 'intensity', 'ring', 'timestamp'],
        'formats': ['<f4', '<f4', '<f4', '<f4', '<u2', '<f8'],
        'offsets': [0, 4, 8, 12, 16, 18],
        'itemsize': 26,
    }
)


def s10_cloud(xyz, height: int = 1, pad: int = 0) -> Cloud:
    """A cloud laid out as the S10 publishes it, its data an array('B') as rclpy gives it."""
    xyz = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
    points = np.zeros(len(xyz), dtype=S10_POINT)
    points['x'], points['y'], points['z'] = xyz.T
    width = len(xyz) // height
    rows = points.tobytes()
    if pad:
        step = width * 26
        rows = b''.join(rows[r * step : (r + 1) * step] + bytes(pad) for r in range(height))
    return Cloud(array.array('B', rows), width, height, 26, width * 26 + pad, S10_FIELDS)


def decode(payload: bytes) -> np.ndarray:
    """The app's decodePoints: int16 x, y, z in cm to metres."""
    return np.frombuffer(payload, dtype='<i2').reshape(-1, 3) / 100.0


def test_the_view_reads_the_buffer_in_place():
    cloud = s10_cloud([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]])
    view = xyz_view(cloud)
    assert view.shape == (1, 2) and np.shares_memory(view, np.frombuffer(cloud.data, np.uint8))
    assert (float(view['x'][0, 1]), float(view['z'][0, 0])) == (4.0, 3.0)


def test_a_full_s10_scan_keeps_at_most_max_points_spread_evenly():
    x = np.linspace(-20.0, 20.0, 98000)
    cloud = s10_cloud(np.column_stack((x, np.full_like(x, 1.0), np.zeros_like(x))))
    points = decode(scan(cloud, None, 1500, 30.0))
    assert len(points) == 1500
    assert points[0, 0] == -20.0 and points[-1, 0] == 20.0  # first and last kept
    gaps = np.diff(points[:, 0])
    assert gaps.min() > 0 and gaps.max() - gaps.min() < 0.02


def test_points_without_return_and_out_of_range_are_left_out():
    xyz = [
        [math.nan, 1.0, 1.0],
        [math.inf, 1.0, 1.0],
        [0.0, 0.0, 0.0],  # some drivers send zeros for no return
        [30.5, 0.0, 0.0],  # beyond range_m
        [1.5, -2.25, 0.5],
        [-29.0, 0.0, 0.0],
    ]
    points = decode(scan(s10_cloud(xyz), None, 100, 30.0))
    assert points.tolist() == [[1.5, -2.25, 0.5], [-29.0, 0.0, 0.0]]


def test_the_mount_moves_points_into_the_base_frame():
    yaw = np.array([[0.0, -1.0, 0.0, 0.1], [1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.3]])
    mount = np.vstack((yaw, [0.0, 0.0, 0.0, 1.0]))  # base <- lidar: 90 deg left, 0.1 m ahead
    points = decode(scan(s10_cloud([[2.0, 0.0, 0.0]]), mount, 100, 30.0))
    assert points.tolist() == [[0.1, 2.0, 0.3]]


def test_the_robot_itself_is_left_out():
    # S10: the LiDAR guards and the wheels lie inside the footprint (0.42, 0.42, 0.23) + 0.05
    guards = [[0.27, 0.0, -0.3], [-0.28, 0.1, -0.3]]
    xyz = [*guards, [0.45, 0.2, 0.0], [0.6, 0.0, 0.0], [0.0, 0.3, 0.0]]

    def body(xy):
        return (np.abs(xy[:, 0]) <= 0.47) & (np.abs(xy[:, 1]) <= 0.28)

    points = decode(scan(s10_cloud(xyz), None, 100, 30.0, body))
    assert points.tolist() == [[0.6, 0.0, 0.0], [0.0, 0.3, 0.0]]


def test_the_body_is_tested_in_the_base_frame_and_max_points_still_hold():
    mount = np.eye(4)
    mount[0, 3] = 0.224  # the S10 front LiDAR, 0.224 m ahead of base_link
    x = np.linspace(0.0, 5.0, 5001)  # lidar frame: base x 0.224 .. 5.224
    cloud = s10_cloud(np.column_stack((x, np.zeros_like(x), np.zeros_like(x))))

    def body(xy):
        return np.abs(xy[:, 0]) <= 0.47

    points = decode(scan(cloud, mount, 100, 30.0, body))
    assert len(points) == 100 and points[:, 0].min() >= 0.47  # cm: 0.4703 sends 47


def preview(xyz, keep: int = 4000) -> Cloud:
    """perception/cloud_preview of a cloud: keep of its returns spread evenly, float32 x, y, z."""
    xyz = np.asarray(xyz, dtype=np.float64)
    returns = xyz[np.isfinite(xyz).all(axis=1) & (xyz != 0.0).any(axis=1)]
    points = returns[spread(len(returns), keep)].astype('<f4')
    fields = {name: (4 * i, FLOAT32) for i, name in enumerate('xyz')}
    return Cloud(array.array('B', points.tobytes()), len(points), 1, 12, 12 * len(points), fields)


def test_the_preview_draws_what_the_whole_cloud_drew():
    """An S10-sized cloud (96 742 points, a third no return) and its 4000-point preview."""
    n = 96_742  # 2 515 292 bytes of 26-byte points: the S10's /LIDAR/POINTS
    i = np.arange(n)
    azimuth = np.linspace(-math.pi, math.pi, n, endpoint=False)
    distance = 0.1 + 39.9 * ((i * 7919) % 1009) / 1009  # scattered over 0.1 .. 40 m
    xyz = np.column_stack((distance * np.cos(azimuth), distance * np.sin(azimuth), np.ones(n)))
    xyz[i % 3 == 1] = (math.nan, 0.0, 0.0)  # no return
    xyz[i % 20 == 7] = 0.0  # an organised cloud's missing return
    mount = np.eye(4)
    mount[0, 3] = 0.224  # the S10 front LiDAR, 0.224 m ahead of base_link

    def body(xy):
        return (np.abs(xy[:, 0]) <= 0.47) & (np.abs(xy[:, 1]) <= 0.28)

    whole = decode(scan(s10_cloud(xyz), mount, 1500, 30.0, body))
    thinned = decode(scan(preview(xyz), mount, 1500, 30.0, body))
    sectors = []
    for points in (whole, thinned):
        assert len(points) == 1500  # max_points, as before
        inside = (np.abs(points[:, 0]) < 0.46) & (np.abs(points[:, 1]) < 0.27)  # cm rounding
        assert not inside.any() and np.allclose(points[:, 2], 1.0)
        assert np.hypot(points[:, 0] - 0.224, points[:, 1]).max() <= 30.01
        angle = np.arctan2(points[:, 1], points[:, 0] - 0.224)
        sectors.append(np.histogram(angle, bins=12, range=(-math.pi, math.pi))[0])
    assert np.abs(sectors[0] - sectors[1]).max() <= 12  # of 125 a sector: the same coverage


def test_a_scan_of_the_preview_has_at_most_the_previews_points():
    """lidar.max_points above perception's preview.max_points: the preview's 4000 points."""
    x = np.linspace(-20.0, 20.0, 96_742)
    xyz = np.column_stack((x, np.ones_like(x), np.zeros_like(x)))
    assert len(decode(scan(s10_cloud(xyz), None, 8000, 30.0))) == 8000
    assert len(decode(scan(preview(xyz), None, 8000, 30.0))) == 4000


def test_payload_is_int16_centimetres_little_endian_clipped():
    payload = scan_payload(np.array([[1.234, -0.006, 400.0], [-500.0, 0.0, 0.004]]))
    assert payload == struct.pack('<6h', 123, -1, 32767, -32768, 0, 0)


def test_organized_cloud_with_padded_rows():
    xyz = np.arange(36, dtype=np.float64).reshape(12, 3) / 10.0 + 0.1
    points = decode(scan(s10_cloud(xyz, height=3, pad=6), None, 100, 30.0))
    assert np.allclose(points, np.round(xyz, 2))


def test_big_endian_float64_cloud():
    data = struct.pack('>3d', 1.5, -2.5, 0.25) * 2
    fields = {'x': (0, FLOAT64), 'y': (8, FLOAT64), 'z': (16, FLOAT64)}
    cloud = Cloud(data, 2, 1, 24, 48, fields, big_endian=True)
    assert decode(scan(cloud, None, 10, 30.0)).tolist() == [[1.5, -2.5, 0.25]] * 2


def test_empty_cloud_is_an_empty_scan():
    assert scan(Cloud(b'', 0, 1, 26, 0, S10_FIELDS), None, 100, 30.0) == b''


@pytest.mark.parametrize(
    ('change', 'match'),
    [
        ({'fields': {'x': (0, FLOAT32), 'y': (4, FLOAT32)}}, 'no x, y and z'),
        ({'fields': {**S10_FIELDS, 'z': (8, FLOAT64)}}, 'not all float32'),
        ({'fields': {**S10_FIELDS, 'z': (24, FLOAT32)}}, 'outside the point'),
        ({'width': 3}, 'bytes for 3 x 1 points'),
        ({'row_step': 20}, 'bytes for 2 x 1 points'),
    ],
)
def test_clouds_that_cannot_be_read(change, match):
    cloud = s10_cloud([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]])
    values = {**cloud.__dict__, **change}
    with pytest.raises(CloudError, match=match):
        xyz_view(Cloud(**values))


@pytest.mark.parametrize(
    ('count', 'keep', 'expected'),
    [(3, 10, [0, 1, 2]), (10, 3, [0, 4, 9]), (10, 1, [0]), (10, 0, []), (0, 5, [])],
)
def test_spread(count, keep, expected):
    assert spread(count, keep).tolist() == expected


def test_spread_is_distinct_and_ordered():
    picked = spread(98000, 6000)
    assert len(picked) == 6000 and picked[0] == 0 and picked[-1] == 97999
    assert (np.diff(picked) > 0).all()
