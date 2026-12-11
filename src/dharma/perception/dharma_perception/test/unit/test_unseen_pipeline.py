"""perception/safety_unseen from the pipeline: off by default, BLOCKED only for invalid input."""

from __future__ import annotations

import math

import numpy as np
import pytest
from two_heads import FRONT, REAR, ROBOT, config, room

from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.pipeline import Frame, SectorPipeline
from dharma_perception.core.sectors import BLOCKED
from dharma_perception.core.tilt import needs_pose
from dharma_utils.math import Pose2D

BEARINGS = -math.pi + (np.arange(72) + 0.5) * (2.0 * math.pi / 72)


def sector(deg: float) -> int:
    return int(np.argmin(np.abs(BEARINGS - math.radians(deg))))


def frame(xyz, odom=None, stamp=0.0) -> Frame:
    return Frame(np.asarray(xyz, float), np.eye(4), stamp, None, odom)


def ready(**visibility) -> SectorPipeline:
    pipeline = SectorPipeline(config(heights=(0.15,), **visibility), ROBOT)
    pipeline.seeing.set_heads([FRONT, REAR], [None, None])
    return pipeline


def test_visibility_off_publishes_no_unseen_scan():
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)
    assert pipeline.seeing is None
    assert pipeline.blocked('x').unseen is None


def test_unknown_head_mounts_read_all_unseen_and_leave_the_scans_alone():
    pipeline = SectorPipeline(config(), ROBOT)
    result = pipeline.process(frame(room()))
    assert not result.blocked_reason
    assert set(result.unseen.tolist()) == {BLOCKED}
    assert result.safety.min() > 2.5  # the room only
    assert set(pipeline.blocked('blind').unseen.tolist()) == {BLOCKED}


def test_the_slab_beside_the_body_is_unseen_and_ahead_is_not():
    result = ready().process(frame(room()))
    assert result.unseen.dtype == np.float32 and len(result.unseen) == 72
    assert result.unseen[sector(90)] < 0.35 and result.unseen[sector(-90)] < 0.35
    assert result.unseen[sector(0)] == pytest.approx(4.0)
    assert result.unseen[sector(180)] == pytest.approx(4.0)
    assert result.unseen.min() > 0.0


def test_a_dead_head_leaves_its_side_unseen():
    ahead_only = room()[room()[:, 0] > 0]
    result = ready().process(frame(ahead_only))
    assert result.unseen[sector(180)] <= 0.5
    assert result.unseen[sector(0)] == pytest.approx(4.0)


def test_recently_seen_space_beside_the_body_stays_known_free_while_driving():
    pipeline = ready(seen_free_sec=1.0)
    for i in range(8):  # 0.7 m/s, 10 Hz
        result = pipeline.process(frame(room(), Pose2D(0.07 * i, 0.0, 0.0), 0.1 * i))
    assert result.unseen[sector(90)] > 0.5  # the slab passed by was seen ahead within 1 s
    for i in range(8, 30):  # standing still: it ages out
        result = pipeline.process(frame(room(), Pose2D(0.49, 0.0, 0.0), 0.1 * i))
    assert result.unseen[sector(90)] < 0.35


def test_an_obstacle_that_enters_the_slab_is_remembered_in_both_scans():
    pipeline = ready()
    box = np.array([[0.6, 0.5, -0.1]] * 6)
    pipeline.process(frame(np.vstack((room(), box)), Pose2D(), 0.0))
    result = pipeline.process(frame(room(), Pose2D(0.5, 0.0, 0.0), 1.0))  # box now beside
    assert len(result.remembered) >= 1
    assert result.safety[sector(79)] < 0.6  # (0.1, 0.5) in base_link
    assert result.front.min() < 0.6


def test_a_return_in_the_band_reads_possibly_in_contact():
    pipeline = ready()
    touching = np.array([[0.02, 0.26, -0.1]] * 4)  # inside the 0.05 m side band
    result = pipeline.process(frame(np.vstack((room(), touching))))
    assert result.unseen[sector(90)] == pytest.approx(0.26, abs=0.01)
    assert result.safety[sector(90)] > 2.5  # not an obstacle: the self filter keeps it out


def test_the_grid_keeps_imu_leveling():
    on = config()
    assert on.memory.enabled and needs_pose(on) == ''
    assert needs_pose(PerceptionConfig()) == 'memory.enabled'
