"""filter.level_source imu: the IMU's roll/pitch levels every cloud, odom -> base without it."""

from __future__ import annotations

import math

import numpy as np
import pytest
from test_tilt import CLOUD, IMU_MOUNT, MEMORY_OFF, PITCH, rotation, sample, scan

from dharma_perception.core.config import FilterConfig, MemoryConfig, PerceptionConfig
from dharma_perception.core.filtering import NO_TILT, tilt_rotation
from dharma_perception.core.tilt import Leveler
from dharma_utils.math import make_transform, quat_from_rpy

DRIFT = math.radians(4.2)  # FAST-LIO's attitude after a reboot under load (S10, 2026-12-10)
IMU_FIRST = PerceptionConfig(
    memory=MemoryConfig(enabled=False), filter=FilterConfig(level_source='imu')
)


def drifted_odom() -> np.ndarray:
    """odom -> base of FAST-LIO, its pitch DRIFT off the body's (x, y, yaw still right)."""
    return make_transform((1.0, 2.0, 0.35), quat_from_rpy(0.0, PITCH + DRIFT, 0.5))


def test_the_default_stays_tf():
    """level_source tf by default: odom -> base levels while the IMU is there, as before."""
    assert FilterConfig().level_source == 'tf' and FilterConfig().leveled
    assert (
        FilterConfig(level_source='imu').leveled and not FilterConfig(level_source='none').leveled
    )
    leveler = Leveler(0.2)
    leveler.add(sample())
    level = leveler.level(drifted_odom(), CLOUD, IMU_MOUNT)
    assert level.source == 'tf'
    np.testing.assert_allclose(level.tilt, tilt_rotation(drifted_odom()))
    assert not Leveler(0.2).imu_first and not Leveler(0.2, imu=False, first='imu').imu_first


def test_the_imu_levels_first_and_odom_gives_the_pose():
    """A drifted odom -> base: the IMU's roll/pitch level the cloud, the pose stays TF's."""
    leveler = Leveler(0.2, first='imu')
    leveler.add(sample(stamp=CLOUD + 0.01))
    level = leveler.level(drifted_odom(), CLOUD, IMU_MOUNT)
    assert level.source == 'imu' and not level.reason
    np.testing.assert_allclose(level.tilt, rotation(0.0, PITCH, 0.0), atol=1e-12)
    assert (level.pose.x, level.pose.y, level.pose.yaw) == pytest.approx((1.0, 2.0, 0.5))
    result = scan(level, IMU_FIRST)
    assert not result.blocked_reason
    assert result.safety.min() == pytest.approx(4.0) and result.front.min() == pytest.approx(8.0)
    # leveled with the drifted TF instead, the floor rises into the band: a phantom obstacle
    tf_level = Leveler(0.2).level(drifted_odom(), CLOUD, IMU_MOUNT)
    assert scan(tf_level, IMU_FIRST).safety.min() < 4.0


def test_without_odometry_the_imu_levels_alone():
    """No odom -> base and no memory: the IMU levels, the cloud has no odom pose."""
    leveler = Leveler(0.2, first='imu')
    leveler.add(sample())
    level = leveler.level(None, CLOUD, IMU_MOUNT)
    assert level.source == 'imu' and level.pose is None
    assert not scan(level, IMU_FIRST).blocked_reason


def test_odometry_levels_without_an_imu_sample():
    """No usable IMU sample near the cloud: odom -> base's roll/pitch level it, the reason kept."""
    stale = Leveler(0.2, first='imu')
    stale.add(sample(stamp=CLOUD - 0.3))
    no_orientation = Leveler(0.2, first='imu')
    no_orientation.add(sample(covariance0=-1.0))
    cases = [
        (Leveler(0.2, first='imu'), 'no IMU message yet'),
        (stale, '-0.30 s from the cloud'),
        (no_orientation, 'no orientation'),
        (Leveler(0.2, imu=False, first='imu'), ''),  # no IMU in the robot profile
    ]
    odom_base = make_transform((1.0, 2.0, 0.35), quat_from_rpy(0.0, PITCH, 0.5))
    for leveler, why in cases:
        level = leveler.level(odom_base, CLOUD, IMU_MOUNT)
        assert level.source == 'tf' and why in level.reason
        np.testing.assert_allclose(level.tilt, tilt_rotation(odom_base))
        assert level.pose is not None and not scan(level, IMU_FIRST).blocked_reason


def test_neither_blocks():
    """No odom -> base and no usable IMU sample: no roll/pitch, every sector BLOCKED."""
    stale = Leveler(0.2, first='imu')
    stale.add(sample(stamp=CLOUD + 0.3))
    for leveler, why in [(Leveler(0.2, first='imu'), 'no IMU message'), (stale, '+0.30 s')]:
        level = leveler.level(None, CLOUD, IMU_MOUNT)
        assert level.tilt is None and level.source == '' and why in level.reason
        assert scan(level, IMU_FIRST).blocked_reason == NO_TILT
    assert scan(Leveler(0.2, first='imu').level(None, CLOUD), MEMORY_OFF).blocked_reason


def test_a_memory_that_needs_the_pose_blocks_without_odometry():
    """memory.enabled with the IMU first: it levels, but a cloud without odom pose BLOCKS."""
    leveler = Leveler(0.2, first='imu', needs_pose='memory.enabled')
    leveler.add(sample())
    level = leveler.level(None, CLOUD, IMU_MOUNT)
    assert level.tilt is None and 'memory.enabled' in level.reason
    with_odom = leveler.level(drifted_odom(), CLOUD, IMU_MOUNT)
    assert with_odom.source == 'imu' and with_odom.pose is not None
    np.testing.assert_allclose(with_odom.tilt, rotation(0.0, PITCH, 0.0), atol=1e-12)
