"""One LiDAR cloud per scan: filtered, then binned; no merge of several sensors."""

from __future__ import annotations

import hashlib
import importlib.util
import math

import numpy as np

from dharma_perception.core.config import DepthConfig, PerceptionConfig
from dharma_perception.core.depth import DepthCloud, View
from dharma_perception.core.filtering import Obstacles
from dharma_perception.core.memory import ObstacleMemory
from dharma_perception.core.pipeline import Frame, SectorPipeline
from dharma_utils.math import Pose2D, make_transform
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
