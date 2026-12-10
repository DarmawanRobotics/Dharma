"""Configuration of the side cameras' obstacles in lidar_sector_node (side_camera.*)."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.config import param


@dataclass(frozen=True)
class SideCameraConfig:
    """The side cameras' obstacles beside the body, merged into perception/safety_scan."""

    enabled: bool = param(
        False,
        live=False,
        doc='merge the fresh side camera obstacles near the body into perception/safety_scan',
    )
    topic: str = param(
        '/side_camera/obstacles',
        live=False,
        doc='sensor_msgs/PointCloud2 (x y z, base frame or fixed to it) of the side cameras',
    )
    max_age: float = param(
        0.6,
        min=0.05,
        max=10.0,
        unit='s',
        live=False,
        doc='received longer ago: adds nothing (warned)',
    )
    max_distance: float = param(
        0.3,
        min=0.0,
        max=2.0,
        unit='m',
        live=False,
        doc='points this close to the body (banded footprint, parts) are obstacles; farther: not',
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        return ['topic: name it when enabled'] if self.enabled and not self.topic else []
