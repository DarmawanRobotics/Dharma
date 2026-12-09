"""The lidar map: voxel keys, the height band, the bound around the robot and the payload."""

from __future__ import annotations

import time

import numpy as np

from dharma_bridge.core.lidar import FLOAT32, Cloud, xyz_view
from dharma_bridge.core.lidarmap import (
    MAX_CLOUD,
    VoxelMap,
    cloud_points,
    map_payload,
    pack,
    transformed,
    unpack,
)
from dharma_utils.math import default_rng

BAND = (-10.0, 10.0)


def test_keys_round_trip_negative_and_positive_indexes():
    index = np.array([[0, 0, 0], [-1, 2, -3], [100000, -100000, 7], [-(2**20) + 2, 2**20 - 2, 0]])
    assert (unpack(pack(index)) == index).all()


def test_a_voxel_is_kept_once_at_its_centre():
    voxels = VoxelMap(0.5, 100, 50.0)
    voxels.add([[1.1, 2.2, 0.3], [1.2, 2.4, 0.1], [-0.2, 0.0, 0.0]], (0.0, 0.0), BAND)
    voxels.add([[1.0, 2.0, 0.0]], (0.0, 0.0), BAND)  # the same voxel again
    assert len(voxels) == 2
    assert sorted(map(tuple, voxels.points())) == [(-0.25, 0.25, 0.25), (1.25, 2.25, 0.25)]


def test_floor_and_ceiling_are_left_out():
    voxels = VoxelMap(0.1, 100, 50.0)
    voxels.add([[1.0, 0.0, 0.02], [1.0, 0.0, 1.0], [1.0, 0.0, 3.0]], (0.0, 0.0), (0.1, 2.0))
    assert len(voxels) == 1 and voxels.points()[0][2] == np.float64(1.05)


def test_the_map_keeps_the_voxels_nearest_the_robot():
    voxels = VoxelMap(1.0, 3, 10.0)
    line = [[x + 0.5, 0.5, 0.5] for x in range(-20, 20)]
    voxels.add(line, (0.1, 0.0), BAND)
    assert sorted(voxels.points()[:, 0]) == [-0.5, 0.5, 1.5]
    voxels.add([], (15.0, 0.0), BAND)  # the robot moved: the old ones are beyond the radius
    assert len(voxels) == 0
    voxels.add(line, (15.1, 0.0), BAND)
    assert sorted(voxels.points()[:, 0]) == [14.5, 15.5, 16.5]
    voxels.clear()
    assert len(voxels) == 0


def test_a_registered_cloud_is_read_moved_and_bounded():
    xyz = np.zeros((50000, 4), dtype='<f4')  # x, y, z and a pad, as a FAST-LIO point starts
    xyz[:, 0] = np.arange(50000) * 1e-3
    xyz[3, 1] = np.nan
    fields = {'x': (0, FLOAT32), 'y': (4, FLOAT32), 'z': (8, FLOAT32)}
    cloud = Cloud(xyz.tobytes(), 50000, 1, 16, 16 * 50000, fields)
    points = cloud_points(xyz_view(cloud))
    assert len(points) <= MAX_CLOUD and np.isfinite(points).all()
    move = np.eye(4)
    move[:3, 3] = (1.0, 2.0, 3.0)
    assert transformed(points[:1], move).tolist() == [[1.0, 2.0, 3.0]]


def test_payload_is_int16_cm_and_drops_what_int16_cannot_hold():
    payload = map_payload([[1.0, -2.5, 0.25], [400.0, 0.0, 0.0]])
    assert np.frombuffer(payload, '<i2').tolist() == [100, -250, 25]
    assert map_payload(np.empty((0, 3))) == b''


def test_a_full_map_is_cheap():
    """12 000 voxels and a 5 000 point cloud: well under the 1 Hz budget (A55: about 4x slower)."""
    rng = default_rng(1)
    voxels = VoxelMap(0.25, 12000, 40.0)
    voxels.add(rng.uniform(-40, 40, (40000, 3)) * [1, 1, 0.02], (0.0, 0.0), BAND)
    cloud = rng.uniform(-30, 30, (5000, 3)) * [1, 1, 0.02]
    start = time.perf_counter()
    for _ in range(10):
        voxels.add(cloud, (0.0, 0.0), BAND)
        map_payload(voxels.points())
    assert len(voxels) == 12000
    assert (time.perf_counter() - start) / 10 < 0.05
