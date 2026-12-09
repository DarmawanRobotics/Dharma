"""Dock source: the site's docked pose while the robot rests on its charging pile."""

from __future__ import annotations

import numpy as np

from dharma_localization.core.sources.base import Measurement, Source
from dharma_utils.math import Pose2D


class DockSource(Source):
    """Turns the docked pose into a measurement of map->base (applied without the gate)."""

    name = 'dock'

    def __init__(self, sigma_xy: float, sigma_yaw: float):
        self.covariance = np.diag([sigma_xy**2, sigma_xy**2, sigma_yaw**2])

    def measure(self, pose: Pose2D, stamp: float = 0.0) -> Measurement | str:
        """Return the measurement of the docked pose, or why there is none."""
        if not pose.is_finite():
            return 'docked pose is not finite'
        return Measurement(pose, self.covariance, stamp, self.name)
