"""The built-in IMU of the Mid-360: specific force in g (as Livox reports it) and yaw rate."""

from __future__ import annotations

import numpy as np

from dharma_sim.core.body import Twist

ACCEL_NOISE_G = 0.002  # 1 sigma per axis
GYRO_NOISE = 0.001  # rad/s, 1 sigma per axis


def imu_sample(twist: Twist, rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    """Return (accelerometer in g, gyro in rad/s) of the level body; z up reads +1 g."""
    accel = np.array([0.0, 0.0, 1.0]) + rng.normal(0.0, ACCEL_NOISE_G, 3)
    gyro = np.array([0.0, 0.0, twist.wz]) + rng.normal(0.0, GYRO_NOISE, 3)
    return accel, gyro
