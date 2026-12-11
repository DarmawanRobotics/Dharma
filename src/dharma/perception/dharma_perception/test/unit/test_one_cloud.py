"""One LiDAR cloud per scan: filtered, then binned; no merge of several sensors."""

from __future__ import annotations

import hashlib
import importlib.util
import math

import numpy as np
import pytest

from dharma_perception.core import filtering, stage
from dharma_perception.core.config import DepthConfig, PerceptionConfig, SafetyConfig
from dharma_perception.core.depth import DepthCloud, View
from dharma_perception.core.filtering import Obstacles
from dharma_perception.core.memory import ObstacleMemory
from dharma_perception.core.pipeline import Frame, SectorPipeline
from dharma_perception.core.sectors import kth_ranges
from dharma_utils.math import Pose2D, default_rng, make_transform, quat_from_rpy
from dharma_utils.robot import RobotProfile

ROBOT = RobotProfile(base_height=0.35)
MOUNT = make_transform((0.13, 0.0, 0.18))
AHEAD = View(0.26, 0.0, 0.0, -0.76, 0.76, 0.55, 3.0)
# Digest of the one-LiDAR scans below, taken from the single-cloud pipeline before the split.
GOLDEN = 'd7c1c095'


def walls(radius: float = 3.0, n: int = 720) -> np.ndarray:
    """A round room around the sensor (sensor frame), 0.2 m above the floor."""
    a = np.linspace(-math.pi, math.pi, n, endpoint=False)
    return np.column_stack((radius * np.cos(a), radius * np.sin(a), np.full(n, 0.2 - 0.53)))


def low_box(x: float) -> np.ndarray:
    """A 12 cm box x m ahead of the base (sensor frame)."""
    return np.array([[x - 0.13, y, 0.12 - 0.53] for y in (-0.05, 0.0, 0.05)])


def frame(xyz, odom=None, stamp=0.0) -> Frame:
    """A level frame from the test mount."""
    return Frame(np.asarray(xyz, float), MOUNT, stamp, np.eye(3), odom or Pose2D())


def digest(results) -> str:
    """Short digest of every array of the results, rounded to 1e-5 (portable across numpy)."""
    h = hashlib.sha256()
    for r in results:
        for a in (r.front, r.safety, r.remembered, r.depth):
            h.update(np.round(np.asarray(a, dtype=float), 5).tobytes())
        h.update(r.blocked_reason.encode())
    return h.hexdigest()[:8]


def test_one_sensor_gives_the_same_scans_as_before():
    """A drive with memory and a depth camera gives the scans of the single-cloud pipeline."""
    config = PerceptionConfig(depth=DepthConfig(enabled=True))
    pipeline = SectorPipeline(config, ROBOT)
    camera = DepthCloud(Obstacles(np.array([[1.4, 0.3]]), np.array([0.1])), 1000, view=AHEAD)
    results = [
        pipeline.process(frame(np.vstack((walls(), low_box(1.0))), stamp=0.0), camera),
        pipeline.process(frame(walls(), Pose2D(0.3, 0.0, 0.1), 0.5), None),
        pipeline.process(frame(walls(), Pose2D(0.5, 0.1, 0.2), 1.0), camera),
        pipeline.process(frame(walls(n=40), Pose2D(0.5, 0.1, 0.2), 1.1), None),
        pipeline.process(frame(walls(), Pose2D(0.6, 0.1, 0.2), 1.2), None),
    ]
    assert digest(results) == GOLDEN


def test_a_cloud_stamped_older_clears_the_memory():
    """Any stamp older than the last one (a replay, a restart) clears the memories."""
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)
    pipeline.process(frame(np.vstack((walls(), low_box(1.0))), stamp=10.0))
    assert len(pipeline.memory) > 0
    later = pipeline.process(frame(walls(), stamp=9.95))
    assert later.safety.min() > 2.5  # the box is forgotten, only the walls remain


def test_there_is_no_merge_of_several_clouds():
    """One LiDAR input (owner, 2026-12-06): merging several LiDARs is the robot's job."""
    assert not hasattr(SectorPipeline, 'merge')
    assert importlib.util.find_spec('dharma_perception.core.fusion') is None
    hidden = ObstacleMemory.hidden.__code__
    assert hidden.co_varnames[: hidden.co_argcount][-1] == 'view'
    assert 'Sequence' not in str(ObstacleMemory.hidden.__annotations__.get('view'))


class TwoPassPipeline(SectorPipeline):
    """The pipeline before the single locate and self mask: the reference of the dense test."""

    def _safety(self, obstacles: Obstacles, polar=None):
        k = self.config.safety.k
        rows, idx, r = self.safety.locate(obstacles.xy)
        counts = np.bincount(idx, minlength=self.safety.num_sectors)
        keep = rows[counts[idx] >= k]
        confirmed = Obstacles(obstacles.xy[keep], obstacles.height[keep])
        return kth_ranges(self.safety, obstacles.xy, k), confirmed, (rows, idx, r)


def dense_cloud(seed: int, n: int = 98000) -> np.ndarray:
    """An S10-sized cloud (sensor frame): room, clutter, floor and returns off the robot's legs."""
    rng = default_rng(seed)
    a = rng.uniform(-math.pi, math.pi, n)
    r = np.where(rng.random(n) < 0.15, rng.uniform(0.05, 0.6, n), rng.uniform(0.6, 9.0, n))
    z = rng.uniform(-0.6, 1.2, n)
    return np.column_stack((r * np.cos(a), r * np.sin(a), z))


@pytest.mark.parametrize('k', [1, 2, 3])
def test_a_dense_cloud_gives_the_scans_of_the_two_pass_pipeline(monkeypatch, k):
    """One locate and one self mask per cloud: every scan, point and memory as with two."""
    config = PerceptionConfig(safety=SafetyConfig(k=k))
    tilt = make_transform(quat=quat_from_rpy(0.02, -0.03, 0.0))[:3, :3]
    clouds = [
        Frame(dense_cloud(i), MOUNT, 0.1 * i, tilt, Pose2D(0.1 * i, 0.0, 0.0)) for i in range(3)
    ]
    pipeline = SectorPipeline(config, ROBOT)
    now = [pipeline.process(f) for f in clouds]

    def two_masks(points, base_height, config, tilt, floor=None):
        points = points[~filtering.self_mask(points, config.body(ROBOT.footprint), 0.0)]
        return filtering.band_points(points, base_height, config, tilt, floor)  # as before

    monkeypatch.setattr(stage, 'band_points', two_masks)
    before = TwoPassPipeline(config, ROBOT)
    then = [before.process(f) for f in clouds]
    for new, old in zip(now, then):
        assert not new.blocked_reason and len(new.obstacles.xy) > 10000
        for name in ('front', 'safety', 'remembered', 'depth'):
            assert np.array_equal(getattr(new, name), getattr(old, name)), name
        assert np.array_equal(new.obstacles.xy, old.obstacles.xy)
        assert np.array_equal(new.obstacles.height, old.obstacles.height)


def test_the_reported_floor_height_moves_the_band():
    """A robot standing taller (reported height) has its floor further down than base_height."""
    from dataclasses import replace

    config = PerceptionConfig()
    robot = RobotProfile(base_height=0.29)  # the box: 0.06 m over this floor, under the band
    cloud = np.vstack((walls(), low_box(1.0)))
    nominal = stage.filter_cloud(config, robot, frame(cloud))
    taller = stage.filter_cloud(config, robot, replace(frame(cloud), floor_height=0.35))
    near = lambda f: int((np.hypot(*f.obstacles.xy.T) < 1.5).sum())  # noqa: E731
    assert near(nominal) == 0
    assert near(taller) == 3  # 0.12 m over the real floor: in the band
    assert taller.view.sensor_height == pytest.approx(0.35 + 0.18)
    assert nominal.view.sensor_height == pytest.approx(0.29 + 0.18)
