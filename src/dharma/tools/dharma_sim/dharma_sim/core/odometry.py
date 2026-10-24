"""
Drift model of the simulated LiDAR-inertial odometry (odom -> base_link).

Every true step dT of the body (base frame) is measured as

    xi = ((1 + scale) dx, (1 + scale) dy, dyaw + bias * dist) + n,   n ~ N(0, Sigma * ds)
    T_odom_base <- T_odom_base * xi

with ds = dist + rotation_weight * |dyaw| the travel of the step, so the error variance grows
linearly with the distance travelled (a random walk) and the biases accumulate with it. The RNG
is passed in (seeded by the scenario), so a run is reproducible.
"""

from __future__ import annotations

import math

import numpy as np

from dharma_sim.core.body import Twist
from dharma_sim.core.config import OdometryNoiseConfig
from dharma_utils.math import Pose2D, compose, inverse


class DriftingOdometry:
    """odom -> base_link from the true motion with scale error, yaw bias and random walk."""

    def __init__(self, config: OdometryNoiseConfig, rng: np.random.Generator, true_pose: Pose2D):
        self.config = config
        self.rng = rng
        self.pose = Pose2D()  # odom -> base: odom is base_link at the (re)start
        self._last_true = true_pose
        self.distance = 0.0  # m travelled since the (re)start

    def restart(self, true_pose: Pose2D):
        """Start over at the current pose, like a restarted odometry (new origin)."""
        self.pose = Pose2D()
        self._last_true = true_pose
        self.distance = 0.0

    def update(self, true_pose: Pose2D) -> Pose2D:
        """Measure the step from the last true pose to true_pose; return odom -> base."""
        step = self._last_true.between(true_pose)
        self._last_true = true_pose
        dist = math.hypot(step.x, step.y)
        ds = dist + self.config.rotation_weight * abs(step.yaw)
        if ds <= 0.0:
            return self.pose
        self.distance += dist
        self.pose = self.pose @ self.measure(step, dist, ds)
        return self.pose

    def measure(self, step: Pose2D, dist: float, ds: float) -> Pose2D:
        """Return the measured increment of a true step."""
        cfg = self.config
        sigma = np.array([cfg.sigma_x, cfg.sigma_y, math.radians(cfg.sigma_yaw_deg)])
        noise = self.rng.standard_normal(3) * sigma * math.sqrt(ds)
        scale = 1.0 + cfg.scale_error
        bias = math.radians(cfg.yaw_bias_deg_per_m) * dist
        return Pose2D(
            scale * step.x + float(noise[0]),
            scale * step.y + float(noise[1]),
            step.yaw + bias + float(noise[2]),
        )


def lio_transform(odom_base: np.ndarray, base_imu: np.ndarray) -> np.ndarray:
    """
    Return FAST-LIO's camera_init -> body (4x4) for odom -> base_link.

    camera_init is the IMU at the (re)start and body the IMU now; with the bridge of
    dharma_localization (odom -> camera_init = T_base_imu, body -> base_link = T_base_imu^-1)
    the chain odom -> camera_init -> body -> base_link gives odom_base back.
    """
    return compose(inverse(base_imu), odom_base, base_imu)


def point_velocity(twist: Twist, xy: tuple[float, float]) -> tuple[float, float]:
    """Return the body-frame velocity (m/s) of a point at xy on the body (v + w x r)."""
    return twist.vx - twist.wz * xy[1], twist.vy + twist.wz * xy[0]
