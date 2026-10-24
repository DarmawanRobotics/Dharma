"""LiDAR model: vertical field of view at the mount height, ranges, floor, dropout, density."""

from __future__ import annotations

from dataclasses import replace
import math
from pathlib import Path

import numpy as np
import pytest

from dharma_sim.core.config import LidarConfig
from dharma_sim.core.lidar import LidarModel
from dharma_sim.core.world import World
from dharma_utils.math import Pose2D

WORLDS = Path(__file__).resolve().parents[2] / 'config' / 'worlds'
BASE_HEIGHT = 0.35
EXACT = LidarConfig(mount_xyz=(0.0, 0.0, 0.15), noise_m=0.0, floor_returns=False)  # h = 0.5 m


def model(config: LidarConfig = EXACT, seed: int = 0) -> LidarModel:
    """A LiDAR 0.5 m above the floor."""
    return LidarModel(config, BASE_HEIGHT, np.random.default_rng(seed))


def ahead(points: np.ndarray, width: float = 0.05) -> np.ndarray:
    """Points straight ahead (|y| < width, x > 0)."""
    return points[(np.abs(points[:, 1]) < width) & (points[:, 0] > 0.0)]


def low_box(x: float, height: float = 0.1) -> np.ndarray:
    """A low circle on the floor x m ahead."""
    return np.array([[x, 0.0, 0.2, height]])


def test_low_obstacle_hidden_below_the_lowest_beam():
    """#10: the -7 deg beam from 0.5 m passes over a 10 cm box at 1 m, and hits it at 4 m."""
    lidar = model()
    assert len(ahead(lidar.scan(World(), Pose2D(), low_box(1.0)))) == 0
    far = ahead(lidar.scan(World(), Pose2D(), low_box(4.0)))
    assert len(far) == 1  # only the lowest ring reaches below 0.1 m there
    assert far[0, 0] == pytest.approx(3.8, abs=0.01)
    assert far[0, 2] == pytest.approx(-3.8 * math.tan(math.radians(7.0)), abs=0.01)


def test_tall_wall_returns_every_ring_up_to_its_top():
    """A 2.5 m wall 1 m ahead returns each ring below its top (52 deg: 0.5 + 1.28 m)."""
    world = World.from_dict({'walls': [[[1.0, -5.0], [1.0, 5.0]]]})
    hits = ahead(model().scan(world, Pose2D()), width=0.01)
    assert len(hits) == EXACT.rings
    assert np.allclose(hits[:, 0], 1.0, atol=1e-3)
    short = World.from_dict({'walls': [{'points': [[1.0, -5.0], [1.0, 5.0]], 'height': 1.0}]})
    seen = ahead(model().scan(short, Pose2D()), width=0.01)
    assert 0 < len(seen) < EXACT.rings and seen[:, 2].max() <= 0.5 + 1e-6  # top at 1.0 m


def test_min_and_max_range():
    """Returns closer than range_min or beyond range_max are lost."""
    world = World.from_dict({'walls': [[[0.3, -5.0], [0.3, 5.0]]]})
    assert len(ahead(model(replace(EXACT, range_min=0.5)).scan(world, Pose2D()))) == 0
    assert len(ahead(model(replace(EXACT, range_min=0.1)).scan(world, Pose2D()))) > 0
    far = World.from_dict({'walls': [[[30.0, -5.0], [30.0, 5.0]]]})
    assert len(ahead(model(replace(EXACT, range_max=20.0)).scan(far, Pose2D()))) == 0


def test_floor_returns_of_the_downward_rings():
    """With floor returns the rings below the horizon hit the floor at h / tan(-e)."""
    points = model(replace(EXACT, floor_returns=True)).scan(World(), Pose2D())
    assert len(points) > 0 and np.allclose(points[:, 2], -0.5, atol=1e-5)
    nearest = np.hypot(points[:, 0], points[:, 1]).min()  # the lowest ring, -7 deg
    assert nearest == pytest.approx(0.5 / math.tan(math.radians(7.0)), rel=1e-4)


def test_noise_and_dropout_are_seeded():
    """Noise and dropout follow the seed: same seed, same scan."""
    world = World.from_yaml(str(WORLDS / 'mall_loop.yaml'))
    noisy = LidarConfig(noise_m=0.02, point_dropout=0.3)
    a = model(noisy, seed=3).scan(world, world.start)
    b = model(noisy, seed=3).scan(world, world.start)
    full = model(LidarConfig(noise_m=0.0), seed=3).scan(world, world.start)
    assert np.array_equal(a, b)
    assert len(a) == pytest.approx(0.7 * len(full), rel=0.05)


def test_scan_follows_the_pose_in_the_sensor_frame():
    """Turning the robot turns the world in the scan; the mount offset shifts the origin."""
    world = World.from_dict({'pillars': [[2.0, 0.0, 0.25]]})
    lidar = model(replace(EXACT, mount_xyz=(0.5, 0.0, 0.15)))
    assert ahead(lidar.scan(world, Pose2D()))[:, 0].min() == pytest.approx(1.25, abs=1e-3)
    turned = lidar.scan(world, Pose2D(1.0, -1.0, math.pi / 2))  # sensor at (1, -0.5)
    left = turned[(turned[:, 1] < 0.0) & (np.abs(turned[:, 0] - 0.5) < 0.3)]
    assert len(left) > 0


def test_mall_world_is_dense_enough_for_perception():
    """Contract: >= 100 points in perception's band (0.1-1.6 m above the floor) per scan."""
    world = World.from_yaml(str(WORLDS / 'mall_loop.yaml'))
    lidar = LidarModel(LidarConfig(), BASE_HEIGHT, np.random.default_rng(0))
    points = lidar.scan(world, world.start)
    above_floor = points[:, 2] + lidar.height
    band = (above_floor > 0.1) & (above_floor < 1.6) & (np.hypot(points[:, 0], points[:, 1]) > 0.5)
    assert band.sum() >= 100
