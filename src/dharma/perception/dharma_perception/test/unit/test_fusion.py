"""Filter each cloud, then merge: one sensor as before, several sensors in one scan."""

from __future__ import annotations

import hashlib
import math

import numpy as np
import pytest

from dharma_perception.core.config import DepthConfig, PerceptionConfig
from dharma_perception.core.depth import DepthCloud, View
from dharma_perception.core.filtering import Obstacles
from dharma_perception.core.fusion import unite
from dharma_perception.core.memory import NearField, ObstacleMemory
from dharma_perception.core.pipeline import Frame, SectorPipeline
from dharma_perception.core.stage import Filtered
from dharma_utils.math import Pose2D, make_transform
from dharma_utils.robot import RobotProfile

ROBOT = RobotProfile(base_height=0.35)
MOUNT = make_transform((0.13, 0.0, 0.18))
VIEW = NearField.of_mount(MOUNT, 0.35, math.radians(-7.0))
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


def seen(xy, stamp=0.0, odom=None, height=0.3) -> Filtered:
    """The filtered set of one sensor with obstacle points at xy (level base frame)."""
    xy = np.asarray(xy, dtype=float).reshape(-1, 2)
    obstacles = Obstacles(xy, np.full(len(xy), height))
    return Filtered(obstacles, stamp, odom or Pose2D(), VIEW)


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


def test_two_sensors_with_one_point_each_confirm_a_sector():
    """safety.k is 2: one point from each of two sensors in one sector gives a range."""
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)
    a, b = seen([[1.5, 0.0]]), seen([[1.5, 0.02]])
    assert pipeline.merge([a], None).safety.min() == pytest.approx(4.0)
    both = pipeline.merge([a, b], None)
    assert not both.blocked_reason
    assert both.safety.min() == pytest.approx(1.5, abs=0.03)


def test_an_older_set_is_moved_to_the_newest_pose():
    """A set taken 0.5 m back is moved by the odometry delta to the newest set's base frame."""
    older = seen([[2.0, 0.0], [2.0, 0.02]], stamp=0.0, odom=Pose2D(0.0, 0.0, 0.0))
    newest = seen(np.empty((0, 2)), stamp=0.1, odom=Pose2D(0.5, 0.0, 0.0))
    united = unite([older, newest])
    np.testing.assert_allclose(united.xy, [[1.5, 0.0], [1.5, 0.02]], atol=1e-9)
    np.testing.assert_allclose(united.height, [0.3, 0.3])
    result = SectorPipeline(PerceptionConfig(), ROBOT).merge([newest, older], None)
    assert result.front.min() == pytest.approx(1.5, abs=0.03)


def test_one_blocked_set_blocks_the_merge():
    """A set with a reason (blind, no leveling) blocks every sector and names the reason."""
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)
    blind = Filtered(Obstacles.empty(), 0.0, Pose2D(), VIEW, reason='LiDAR blind: covered')
    result = pipeline.merge([seen([[1.5, 0.0]] * 2), blind], None)
    assert result.blocked_reason == 'LiDAR blind: covered'
    assert 'no cloud' in pipeline.merge([], None).blocked_reason


def test_interleaved_stamps_of_several_sensors_do_not_clear_the_memory():
    """Two sets stamped a little older than the last merge keep the memory; a rewind clears it."""
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)

    def both(stamp, first):
        return [
            pipeline.filter(frame(first, stamp=stamp)),
            pipeline.filter(frame(walls(), stamp=stamp)),
        ]

    pipeline.merge(both(10.0, np.vstack((walls(), low_box(1.0)))))
    later = pipeline.merge(both(9.95, walls()))
    assert len(pipeline.memory) > 0
    assert later.safety.min() == pytest.approx(1.0, abs=0.06)
    rewound = pipeline.merge(both(5.0, walls()))  # the clock went back: replay, restart
    assert rewound.safety.min() > 2.5  # the box is forgotten, only the walls remain


def test_one_sensor_stamped_older_clears_the_memory_as_before():
    """With one cloud per merge, any stamp older than the last one still clears the memories."""
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)
    pipeline.process(frame(np.vstack((walls(), low_box(1.0))), stamp=10.0))
    later = pipeline.process(frame(walls(), stamp=9.95))
    assert later.safety.min() > 2.5  # the box is forgotten, only the walls remain


def test_a_sensor_leaving_the_merge_does_not_clear_the_memory():
    """Of two sensors, the older one alone after the newer leaves keeps the remembered box."""
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT, sources=2)
    box = pipeline.filter(frame(np.vstack((walls(), low_box(1.0))), stamp=10.0))
    pipeline.merge([box, pipeline.filter(frame(walls(), stamp=10.15))])
    alone = pipeline.merge([pipeline.filter(frame(walls(), stamp=10.1))])
    assert alone.safety.min() == pytest.approx(1.0, abs=0.06)


def test_sets_without_an_odom_pose_are_not_merged():
    """Several sets block with a reason when one has no odom pose, instead of mixing frames."""
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)
    older = Filtered(Obstacles(np.array([[2.0, 0.0]] * 2), np.full(2, 0.3)), 0.0, None, VIEW)
    result = pipeline.merge([older, seen([[1.5, 0.0]] * 2, stamp=0.1)], None)
    assert 'odom' in result.blocked_reason
    assert np.all(result.safety == pipeline.safety.blocked())
    with pytest.raises(ValueError):
        unite([older, seen([[1.5, 0.0]], stamp=0.1)])


def test_a_set_older_than_the_input_timeout_is_not_merged():
    """A set older than input.timeout_sec relative to the newest blocks, it is not current."""
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)
    timeout = pipeline.config.input.timeout_sec
    stale = seen([[2.0, 0.0]] * 2, stamp=10.0 - timeout - 0.1)
    result = pipeline.merge([stale, seen([[1.5, 0.0]] * 2, stamp=10.0)], None)
    assert 'older than the newest' in result.blocked_reason
    fresh = seen([[2.0, 0.0]] * 2, stamp=10.0 - timeout + 0.1)
    assert not pipeline.merge([fresh, seen([[1.5, 0.0]] * 2, stamp=10.0)], None).blocked_reason


def test_a_remembered_point_one_sensor_sees_is_not_hidden():
    """The memory keeps a point only while it is below the lowest beam of every sensor."""
    memory = ObstacleMemory(memory_sec=5.0, radius=5.0, resolution=0.05, max_cells=100)
    memory.update(Pose2D(), np.array([[0.5, 0.0]]), np.array([0.1]), now=0.0)
    far = NearField(0.3, math.radians(30.0), (-1.0, 0.0))  # sees the floor at the point
    assert len(memory.hidden(Pose2D(), 0.5, VIEW)) == 1
    assert len(memory.hidden(Pose2D(), 0.5, [VIEW])) == 1
    assert len(memory.hidden(Pose2D(), 0.5, [VIEW, far])) == 0


def test_each_cloud_carries_the_lowest_beam_of_its_sensor():
    """A frame's lowest_beam_deg sets its near-field view; without one memory.lower_fov_deg."""
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)
    assert pipeline.filter(frame(walls())).view == VIEW
    steep = Frame(walls(), MOUNT, 0.0, np.eye(3), Pose2D(), lowest_beam_deg=-30.0)
    assert pipeline.filter(steep).view == NearField.of_mount(MOUNT, 0.35, math.radians(-30.0))
