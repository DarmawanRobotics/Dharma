"""Operator source: an RViz 2D Pose Estimate (trusted, applied without gate)."""

import math

import numpy as np

from dharma_localization.core.sources.base import Measurement, Source
from dharma_utils.math import Pose2D

DEFAULT_SIGMA_XY = 0.25
DEFAULT_SIGMA_YAW = math.radians(10.0)


class PoseEstimateSource(Source):
    """Turns an operator pose (and its covariance, when usable) into a measurement."""

    name = 'pose_estimate'

    def measure(self, pose: Pose2D, covariance=None, stamp: float = 0.0) -> Measurement | str:
        """Return the measurement; an unusable covariance falls back to the default sigmas."""
        if not pose.is_finite():
            return 'pose estimate is not finite'
        cov = np.diag([DEFAULT_SIGMA_XY**2, DEFAULT_SIGMA_XY**2, DEFAULT_SIGMA_YAW**2])
        if covariance is not None:
            given = np.asarray(covariance, dtype=float).reshape(3, 3)
            if np.all(np.isfinite(given)) and np.all(np.linalg.eigvalsh(given) > 1e-9):
                cov = given
        return Measurement(pose, cov, stamp, self.name)
