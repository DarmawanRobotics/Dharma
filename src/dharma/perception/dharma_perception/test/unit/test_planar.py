"""A planar (2D) cloud whose plane misses the height band is blind, never free."""

from __future__ import annotations

import math

import numpy as np

from dharma_perception.core.config import BlindConfig, FilterConfig, PerceptionConfig
from dharma_perception.core.pipeline import Frame, SectorPipeline
from dharma_perception.core.sectors import BLOCKED
from dharma_utils.math import Pose2D, make_transform, quat_from_rpy
from dharma_utils.robot import RobotProfile

ROBOT = RobotProfile(base_height=0.35)


def scan(radius: float = 3.0, n: int = 720) -> np.ndarray:
    """A round room in the scan plane (z = 0 in the sensor frame), a box 1 m ahead."""
    a = np.linspace(-math.pi, math.pi, n, endpoint=False)
    r = np.where(np.abs(a) < 0.05, 1.0, radius)
    return np.column_stack((r * np.cos(a), r * np.sin(a), np.zeros(n)))


def planar(z: float, tilt=None) -> Frame:
    """A level 360 deg LaserScan frame with its plane z m above base_link."""
    tilt = np.eye(3) if tilt is None else tilt
    return Frame(scan(), make_transform((0.0, 0.0, z)), 0.0, tilt, Pose2D(), planar=True)


def test_a_scan_plane_inside_the_band_sees_the_box():
    """The plane 0.55 m above the floor: the box 1 m ahead is in the safety scan."""
    result = SectorPipeline(PerceptionConfig(), ROBOT).process(planar(0.2))
    assert not result.blocked_reason
    assert result.safety.min() == np.float32(1.0)


def test_a_scan_plane_below_the_band_blocks_and_names_the_parameters():
    """The plane 0.05 m above the floor (below filter.height_min 0.10): every sector BLOCKED."""
    result = SectorPipeline(PerceptionConfig(), ROBOT).process(planar(-0.3))
    assert set(result.safety.tolist()) == {BLOCKED}
    assert 'filter.height_min' in result.blocked_reason
    assert '0.05 m' in result.blocked_reason


def test_a_scan_plane_above_the_band_blocks():
    """filter.height_max below the plane: every sector BLOCKED, not free."""
    config = PerceptionConfig(filter=FilterConfig(height_max=0.5))
    result = SectorPipeline(config, ROBOT).process(planar(0.2))
    assert set(result.safety.tolist()) == {BLOCKED}
    assert 'filter.height_max' in result.blocked_reason


def test_a_scan_plane_tilted_out_of_the_band_blocks():
    """A pitch that tips most of the plane out of the band leaves too few points: BLOCKED."""
    config = PerceptionConfig(blind=BlindConfig(min_points=300))
    assert not SectorPipeline(config, ROBOT).process(planar(0.2)).blocked_reason
    tilt = make_transform(quat=quat_from_rpy(0.0, 0.6, 0.0))[:3, :3]
    result = SectorPipeline(config, ROBOT).process(planar(0.2, tilt))
    assert set(result.safety.tolist()) == {BLOCKED}
    assert 'blind' in result.blocked_reason
