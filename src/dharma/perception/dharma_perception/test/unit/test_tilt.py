"""Leveling without odometry: odom -> base TF first, the robot's IMU when TF has none."""

from __future__ import annotations

import math

import numpy as np
import pytest

from dharma_perception.core.config import (
    DepthConfig,
    FilterConfig,
    MemoryConfig,
    PerceptionConfig,
)
from dharma_perception.core.filtering import NO_TILT, tilt_rotation
from dharma_perception.core.pipeline import Frame, SectorPipeline
from dharma_perception.core.tilt import (
    GRAVITY_TAU,
    Gravity,
    ImuSample,
    Leveler,
    SourceLog,
    described_imu,
    imu_tilt,
    needs_pose,
    roll_pitch_deg,
    tf_gap,
)
from dharma_utils.math import (
    default_rng,
    make_transform,
    quat_from_matrix,
    quat_from_rpy,
    quat_to_matrix,
)
from dharma_utils.robot import OdometrySource, RobotProfile, SensorNames

ROBOT = RobotProfile(base_height=0.35)
MOUNT = make_transform((0.0, 0.0, 0.2))  # base_link -> LiDAR
IMU_MOUNT = np.eye(3)  # base_link -> imu_link (the S10's: identity rotation)
PITCH = math.radians(3.0)  # body pitched 3 deg nose down
CLOUD = 100.0  # s, the cloud's stamp
MEMORY_OFF = PerceptionConfig(memory=MemoryConfig(enabled=False))
G = 9.81


def rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Return a 3x3 rotation from roll, pitch, yaw."""
    return make_transform(quat=quat_from_rpy(roll, pitch, yaw))[:3, :3]


def sample(roll=0.0, pitch=PITCH, yaw=1.0, stamp=CLOUD, covariance0=0.0) -> ImuSample:
    """An IMU orientation of the body in a gravity-aligned world, heading yaw."""
    return ImuSample(stamp, quat_from_rpy(roll, pitch, yaw), covariance0, 'imu_link')


def accel(quat, forward: float = 0.0) -> tuple[float, float, float]:
    """The accelerometer of an IMU at quat (world <- imu) accelerating forward (m/s^2)."""
    world_imu = quat_to_matrix(quat)
    return tuple(world_imu.T @ (world_imu[:, 0] * forward + [0.0, 0.0, G]))


def feed_imu(leveler: Leveler, quat, measured, until: float = CLOUD, rate: float = 200.0):
    """Feed GRAVITY_TAU + 0.1 s of samples at quat whose accelerometer reads measured."""
    n = int((GRAVITY_TAU + 0.1) * rate)
    for i in range(n, -1, -1):
        leveler.add(ImuSample(until - i / rate, tuple(quat), 0.0, 'imu_link', measured))


def floor_cloud(pitch: float = PITCH) -> np.ndarray:
    """The floor beyond 1 m as the LiDAR of a body pitched down by pitch sees it."""
    xs, ys = np.meshgrid(np.linspace(-6, 6, 61), np.linspace(-6, 6, 61))
    floor = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, -ROBOT.base_height)))
    floor = floor[np.hypot(floor[:, 0], floor[:, 1]) > 1.0]
    return floor @ rotation(0.0, pitch, 0.0) - [0.0, 0.0, 0.2]


def scan(level, config: PerceptionConfig = MEMORY_OFF):
    """Return the scans of the pitched floor cloud leveled as level says."""
    frame = Frame(floor_cloud(), MOUNT, CLOUD, level.tilt, level.pose)
    return SectorPipeline(config, ROBOT).process(frame)


def test_tf_comes_first():
    """With odom -> base on TF the IMU is not used: TF tilt, odom pose, source tf."""
    leveler = Leveler(0.2)
    leveler.add(sample(pitch=0.0))
    odom_base = make_transform((1.0, 2.0, 0.35), quat_from_rpy(0.0, PITCH, 0.5))
    level = leveler.level(odom_base, CLOUD, IMU_MOUNT)
    assert level.source == 'tf' and level.pose is not None
    np.testing.assert_allclose(level.tilt, tilt_rotation(odom_base))
    result = scan(level)
    assert not result.blocked_reason
    assert result.safety.min() == pytest.approx(4.0)  # the floor is no obstacle


def test_tf_is_aged_against_the_cloud_not_the_clock():
    """odom -> base 0.15 s behind the cloud levels it, however late the node reads the cloud."""
    assert tf_gap(CLOUD - 0.15, CLOUD, 0.2) == ''
    assert tf_gap(CLOUD + 0.15, CLOUD, 0.2) == ''  # newer: the cloud waited, odometry did not
    assert '-0.25 s from the cloud' in tf_gap(CLOUD - 0.25, CLOUD, 0.2)
    assert 'filter.tilt_max_age 0.2' in tf_gap(CLOUD - 0.6, CLOUD, 0.2)


def test_a_fresh_imu_levels_when_tf_is_missing():
    """No TF, a fresh IMU: its roll/pitch without the yaw, no odom pose, the scan not BLOCKED."""
    leveler = Leveler(0.2)
    leveler.add(sample(roll=0.01, yaw=2.5, stamp=CLOUD + 0.1))
    level = leveler.level(None, CLOUD, IMU_MOUNT)
    assert level.source == 'imu' and level.pose is None and not level.reason
    np.testing.assert_allclose(level.tilt, rotation(0.01, PITCH, 0.0), atol=1e-12)
    assert roll_pitch_deg(level.tilt) == (pytest.approx(0.57), pytest.approx(3.0))
    result = scan(level)
    assert not result.blocked_reason
    assert result.safety.min() == pytest.approx(4.0) and result.front.min() == pytest.approx(8.0)


def test_the_imu_sample_at_the_cloud_stamp_levels_it():
    """The gait pitches the body: the sample stamped nearest the cloud, not the newest, counts."""
    leveler = Leveler(0.2)
    for i in range(-40, 41):  # 200 Hz around the cloud, pitch swinging 3 deg
        leveler.add(sample(pitch=PITCH * math.cos(i * 0.1), stamp=CLOUD + i * 0.005))
    assert leveler.newest().stamp == pytest.approx(CLOUD + 0.2)
    assert leveler.nearest(CLOUD + 0.0012).stamp == pytest.approx(CLOUD)
    level = leveler.level(None, CLOUD, IMU_MOUNT)
    np.testing.assert_allclose(level.tilt, rotation(0.0, PITCH, 0.0), atol=1e-12)
    assert not scan(level).blocked_reason


def test_unleveled_the_pitched_floor_would_be_an_obstacle():
    """Why the tilt matters: the same cloud taken as level sees the floor ahead as a wall."""
    result = scan(Leveler(0.2).level(np.eye(4), CLOUD))
    assert not result.blocked_reason and result.front.min() < 8.0


def test_neither_tf_nor_a_usable_imu_blocks_as_before():
    """No TF and no IMU, one far from the cloud, or one without orientation: BLOCKED."""
    stale = Leveler(0.2)
    stale.add(sample(stamp=CLOUD - 0.3))
    ahead = Leveler(0.2)
    ahead.add(sample(stamp=CLOUD + 0.3))  # another clock than the LiDAR's
    none = Leveler(0.2)
    none.add(sample(covariance0=-1.0))
    zeros = Leveler(0.2)
    zeros.add(ImuSample(CLOUD, (0.0, 0.0, 0.0, 0.0)))
    cases = [
        (Leveler(0.2, imu=False), 'no IMU'),
        (Leveler(0.2), 'no IMU message'),
        (stale, '-0.30 s from the cloud'),
        (ahead, '+0.30 s from the cloud'),
        (none, 'no orientation'),
        (zeros, 'no rotation'),
    ]
    for leveler, why in cases:
        level = leveler.level(None, CLOUD, IMU_MOUNT)
        assert level.tilt is None and level.source == '' and why in level.reason
        assert scan(level).blocked_reason == NO_TILT


def test_the_message_default_orientation_is_refused():
    """livox_ros_driver2 fills no orientation: (0, 0, 0, 1) on a pitched body is no level base."""
    leveler = Leveler(0.2)
    leveler.add(ImuSample(CLOUD, (0.0, 0.0, 0.0, 1.0), 0.0))  # the MID-360's /livox/imu
    level = leveler.level(None, CLOUD, IMU_MOUNT)
    assert level.tilt is None and level.source == '' and 'message default' in level.reason
    assert scan(level).blocked_reason == NO_TILT  # as before: never a falsely clear scan
    # its accelerometer (in g) does not let it through either
    listened = Leveler(0.2)
    feed_imu(listened, (0.0, 0.0, 0.0, 1.0), np.array(accel(quat_from_rpy(0, PITCH, 0))) / G)
    assert 'message default' in listened.level(None, CLOUD, IMU_MOUNT).reason


def test_an_orientation_against_the_accelerometer_is_refused():
    """The orientation's up 15 deg from the low-passed accelerometer's: not the attitude."""
    drifted = Leveler(0.2)
    feed_imu(drifted, quat_from_rpy(0.0, PITCH, 1.0), accel(quat_from_rpy(0.26, PITCH, 1.0)))
    level = drifted.level(None, CLOUD, IMU_MOUNT)
    assert level.tilt is None and "15 deg from its accelerometer's gravity" in level.reason
    assert scan(level).blocked_reason == NO_TILT
    agrees = Leveler(0.2)
    feed_imu(agrees, quat_from_rpy(0.0, PITCH, 1.0), accel(quat_from_rpy(0.0, PITCH, 1.0)))
    level = agrees.level(None, CLOUD, IMU_MOUNT)
    np.testing.assert_allclose(level.tilt, rotation(0.0, PITCH, 0.0), atol=1e-12)


def test_braking_and_the_gait_do_not_refuse_a_true_attitude():
    """Braking at 1 m/s^2 (5.8 deg) under the gait's bursts: the low-pass keeps it within 10."""
    leveler = Leveler(0.2)
    quat = quat_from_rpy(0.0, PITCH, 1.0)
    bursts = default_rng(3).normal(0.0, 4.0, (400, 3))  # m/s^2, the feet landing
    for i, burst in enumerate(bursts):
        measured = np.array(accel(quat, forward=-1.0)) + burst
        leveler.add(ImuSample(CLOUD - (len(bursts) - 1 - i) / 200.0, quat, 0.0, '', measured))
    level = leveler.level(None, CLOUD, IMU_MOUNT)
    assert level.source == 'imu' and not level.reason


def test_the_accelerometer_low_pass():
    """The mean until GRAVITY_TAU is covered (None before); time back or a gap starts over."""
    gravity = Gravity()
    assert gravity.add(0.0, (0.0, 0.0, G)) is None
    assert gravity.add(0.5, (0.0, 0.0, G)) is None
    assert gravity.add(1.0, (1.0, 0.0, G)) == pytest.approx((0.5, 0.0, G))  # dt / tau: 0.5
    assert gravity.add(0.9, (0.0, 0.0, G)) is None  # time went back (bag loop): a new start
    assert gravity.add(5.0, (0.0, 0.0, G)) is None  # a 4 s gap: a new start
    assert gravity.add(6.0, (0.0, 0.0, 0.0)) is None  # no accelerometer: no cross-check
    assert gravity.add(6.1, None) is None


def test_a_change_of_source_is_logged_with_the_current_one_last():
    """FAST-LIO hovering at tilt_max_age: a change inside 5 s waits, the last line is right."""
    log = SourceLog(5.0)
    assert log.changed('imu', 0.0) and log.source == 'imu'
    assert not log.changed('imu', 0.1)
    assert not log.changed('tf', 0.3)  # inside 5 s: not logged, and not taken as logged
    assert not log.changed('imu', 0.6)  # back to the one logged: nothing to say
    assert not log.changed('tf', 0.9) and log.source == 'imu'
    assert log.changed('tf', 5.1) and log.source == 'tf'  # the window over: the current one


def test_no_mount_tf_no_imu_tilt():
    """The IMU frame without TF to the base: no roll/pitch (the mount is not guessed)."""
    leveler = Leveler(0.2)
    leveler.add(sample())
    level = leveler.level(None, CLOUD, None)
    assert level.tilt is None and "'imu_link'" in level.reason


def test_the_mount_turns_the_imu_into_the_base():
    """An IMU mounted turned 90 deg: what it reports as its roll is the body's pitch."""
    mount = rotation(0.0, 0.0, math.pi / 2)  # base <- imu: the IMU's x is the base's y
    world_base = rotation(0.0, PITCH, 0.7)
    tilt, reason = imu_tilt(quat_from_matrix(world_base @ mount), mount)  # world <- imu
    assert not reason
    np.testing.assert_allclose(tilt, rotation(0.0, PITCH, 0.0), atol=1e-9)


def test_an_orientation_that_is_not_z_up_is_refused():
    """Upside down (a z-down world, or a wrong frame): refused, not used to level."""
    tilt, reason = imu_tilt(quat_from_rpy(math.pi, 0.0, 0.0), IMU_MOUNT)
    assert tilt is None and 'not z-up' in reason
    tilt, reason = imu_tilt(quat_from_rpy(math.radians(29.0), 0.0, 0.0), IMU_MOUNT)
    assert tilt is not None and not reason


def test_the_described_imu_of_the_robot_profile():
    """robot.odometry.imu names the IMU, else the first listed one; none listed: empty."""
    listed = SensorNames(lidars=('main',), imus=('a', 'b'))
    assert described_imu(RobotProfile(sensors=listed)) == 'a'
    odometry = OdometrySource(imu='b')
    assert described_imu(RobotProfile(sensors=listed, odometry=odometry)) == 'b'
    assert described_imu(RobotProfile()) == ''


def test_a_memory_needs_the_odom_pose():
    """The obstacle memories place points in odom: with one on, the IMU does not level."""
    assert needs_pose(PerceptionConfig()) == 'memory.enabled'
    assert needs_pose(MEMORY_OFF) == ''
    camera = DepthConfig(enabled=True, memory_sec=6.0)
    with_camera = PerceptionConfig(memory=MemoryConfig(enabled=False), depth=camera)
    assert needs_pose(with_camera) == 'depth.memory_sec'
    assert FilterConfig().imu_fallback
