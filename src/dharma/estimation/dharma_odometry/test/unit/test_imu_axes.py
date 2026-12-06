"""IMU samples in the estimator body axes, rotated by the TF of the IMU frame (A4)."""

from __future__ import annotations

import numpy as np

from dharma_odometry.core.config import StillConfig
from dharma_odometry.core.still import StillGate, imu_frames, to_body

FLIP = np.diag([1.0, -1.0, -1.0])  # body <- IMU: the IMU mounted upside down (roll 180 deg)
# body <- IMU: pitched 90 deg (IMU x along body -z); not its own inverse, so it pins the direction
PITCH = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])


def test_no_body_frame_keeps_the_imu_axes():
    assert imu_frames('imu_link', '', '') is None


def test_body_frame_equal_to_the_imu_frame_needs_no_tf():
    assert imu_frames('os_imu', '', 'os_imu') is None


def test_body_frame_needs_the_tf_of_the_imu_frame():
    assert imu_frames('imu_link', '', 'base_link') == ('base_link', 'imu_link')


def test_described_frame_wins_over_the_header():
    assert imu_frames('livox_frame', 'front_imu', 'base_link') == ('base_link', 'front_imu')


def test_no_frame_at_all_keeps_the_imu_axes():
    assert imu_frames('', '', 'base_link') is None


def test_to_body_rotates_gyro_and_acc():
    gyro, acc = to_body(FLIP, (0.0, 0.1, 0.2), (0.0, 0.0, -1.0))
    assert np.allclose(gyro, (0.0, -0.1, -0.2)) and np.allclose(acc, (0.0, 0.0, 1.0))


def test_to_body_rotates_body_from_imu_not_back():
    """IMU x along body -z: gravity read on IMU -x is body +z, a turn about IMU z is body x."""
    gyro, acc = to_body(PITCH, (0.0, 0.0, 0.3), (-1.0, 0.0, 0.0))
    assert np.allclose(gyro, (0.3, 0.0, 0.0)) and np.allclose(acc, (0.0, 0.0, 1.0))


def test_an_inverted_imu_passes_the_still_gate():
    """An IMU upside down on a level robot: level once rotated into the body."""
    gate = StillGate(StillConfig(still_sec=0.5, timeout_sec=0.0), start=0.0)
    t = 0.0
    for k in range(100):
        t = k / 100.0
        gate.add(t, *to_body(FLIP, (0.0, 0.0, 0.0), (0.0, 0.0, -1.0)))
    decision = gate.decide(t)
    assert decision.release and not decision.forced


def test_a_skipped_sample_names_why_the_gate_holds():
    gate = StillGate(StillConfig(timeout_sec=0.0), start=0.0)
    gate.skip('no TF base_link <- imu_link')
    assert gate.decide(1.0).reason == 'no TF base_link <- imu_link'
