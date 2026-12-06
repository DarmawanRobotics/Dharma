"""Coverage: a sector that no usable LiDAR sees is BLOCKED, never free."""

from __future__ import annotations

import math

import numpy as np

from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.coverage import Coverage, unseen
from dharma_perception.core.pipeline import Frame, SectorPipeline
from dharma_perception.core.sectors import BLOCKED, SectorLayout
from dharma_utils.math import Pose2D, make_transform, quat_from_rpy
from dharma_utils.robot import RobotProfile

ROBOT = RobotProfile(base_height=0.35)
FRONT = make_transform((0.3, 0.0, 0.18))
REAR = make_transform((-0.3, 0.0, 0.18), quat_from_rpy(0.0, 0.0, math.pi))
HALF = (-math.pi / 2.0, math.pi / 2.0)  # a sensor that sees the half circle ahead of it


def walls(radius: float = 3.0, n: int = 720, fov=None) -> np.ndarray:
    """A round room around the sensor (sensor frame), 0.2 m above the floor, inside fov."""
    a = np.linspace(-math.pi, math.pi, n, endpoint=False)
    if fov is not None:
        a = a[(a >= fov[0]) & (a <= fov[1])]
    return np.column_stack((radius * np.cos(a), radius * np.sin(a), np.full(len(a), -0.33)))


def frame(mount, fov=None, stamp=0.0) -> Frame:
    """A level frame of the room from mount; fov: the azimuths its sensor sees."""
    return Frame(walls(fov=fov), mount, stamp, np.eye(3), Pose2D(), fov=fov)


def behind(layout) -> np.ndarray:
    """True for the sectors whose centre lies behind the base (|azimuth| > 100 deg)."""
    centres = layout.angle_min + (np.arange(layout.num_sectors) + 0.5) * layout.increment
    return np.abs(np.mod(centres + math.pi, 2.0 * math.pi) - math.pi) > math.radians(100.0)


def test_a_cloud_without_a_field_of_view_covers_the_full_circle():
    """No fov (every 3D adapter today): every sector is seen, as before."""
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)
    result = pipeline.process(Frame(walls(), FRONT, 0.0, np.eye(3), Pose2D()))
    assert not result.blocked_reason
    assert (result.safety > BLOCKED).all()


def test_the_sectors_outside_the_field_of_view_are_blocked():
    """A sensor that sees the half circle ahead leaves the sectors behind BLOCKED, not free."""
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)
    result = pipeline.process(frame(FRONT, HALF))
    rear = behind(pipeline.safety)
    assert not result.blocked_reason
    assert (result.safety[rear] == BLOCKED).all()
    assert (result.safety[~rear] > BLOCKED).any()
    assert (result.front > BLOCKED).all()  # the front scan is the half circle ahead


def test_an_optional_rear_lidar_that_leaves_leaves_its_side_blocked():
    """Front and rear half-circle LiDARs: when the rear one is left out, the rear is BLOCKED."""
    config = PerceptionConfig()
    pipeline = SectorPipeline(config, ROBOT, sources=2)
    front, rear = pipeline.filter(frame(FRONT, HALF)), pipeline.filter(frame(REAR, HALF))
    both = pipeline.merge([front, rear])
    assert not both.blocked_reason
    assert (both.safety > BLOCKED).all()
    alone = pipeline.merge([front])
    assert not alone.blocked_reason
    assert (alone.safety[behind(pipeline.safety)] == BLOCKED).all()


def test_coverage_follows_the_mount_rotation():
    """A rear-facing sensor sees behind the base; upside down, its azimuths are mirrored."""
    rear = Coverage(-0.5, 0.5, REAR[:3, :3])
    assert rear.contains(np.array([math.pi, 0.0])).tolist() == [True, False]
    flipped = Coverage(0.1, 1.0, make_transform(quat=quat_from_rpy(math.pi, 0.0, 0.0))[:3, :3])
    assert flipped.contains(np.array([-0.5, 0.5])).tolist() == [True, False]
    assert Coverage(-math.pi, math.pi, np.eye(3)).contains(np.array([3.0, -3.0])).all()


def bare(mount, fov=None) -> Frame:
    """A level frame of the room (inside fov) from a sensor that reports no field of view."""
    return Frame(walls(fov=fov), mount, 0.0, np.eye(3), Pose2D())


def test_without_a_field_of_view_a_left_out_lidar_blocks_where_no_other_had_returns():
    """3D LiDARs: the rear one left out, the sectors the front one had no returns in BLOCKED."""
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT, sources=2)
    front, rear = pipeline.filter(bare(FRONT, HALF)), pipeline.filter(bare(REAR, HALF))
    assert (pipeline.merge([front, rear]).safety > BLOCKED).all()  # every LiDAR merged
    alone = pipeline.merge([front])
    rear_side = behind(pipeline.safety)
    assert not alone.blocked_reason
    assert (alone.safety[rear_side] == BLOCKED).all()
    assert (alone.safety[~rear_side] > BLOCKED).any()
    assert (alone.front[1:-1] > BLOCKED).all()  # the outer two: beside the mount, no returns


def test_without_a_field_of_view_one_lidar_alone_never_blocks_by_returns():
    """One LiDAR (sources 1) with returns ahead only: the sectors behind stay free, as before."""
    result = SectorPipeline(PerceptionConfig(), ROBOT).process(bare(FRONT, HALF))
    assert not result.blocked_reason
    assert (result.safety > BLOCKED).all()


def test_returns_on_the_robot_body_do_not_count_as_seeing():
    """Points the self filter removes (the robot body) do not make a sector seen."""
    body = np.array([[-0.5, 0.0, 0.0], [-0.6, 0.001, 0.0]])  # behind the front mount, on the base
    cloud = np.vstack((walls(fov=HALF), body))
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT, sources=2)
    front = pipeline.filter(Frame(cloud, FRONT, 0.0, np.eye(3), Pose2D()))
    assert pipeline.merge([front]).safety[pipeline.safety.num_sectors // 2] > BLOCKED  # ahead
    assert pipeline.merge([front]).safety[0] == BLOCKED  # behind: only the body


def test_a_sector_split_between_two_fields_of_view_is_seen():
    """Two sensors that each see part of one sector see it whole together: not BLOCKED."""
    layout = SectorLayout.circle(4, 0.1, 10.0)  # the third sector spans 0 .. 90 deg
    split = [Coverage(-1.0, 0.8, np.eye(3)), Coverage(0.7, 3.0, np.eye(3))]
    assert unseen(layout, split).tolist() == [True, True, False, True]
    assert unseen(layout, split, [np.empty(0), np.empty(0)]).tolist() == [True, True, False, True]
