"""Configuration of the static/moving classification of lidar_sector_node (moving.*)."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.config import param


@dataclass(frozen=True)
class MovingConfig:
    """Static obstacles on the visibility grid; the rest on perception/safety_moving."""

    enabled: bool = param(
        False,
        live=False,
        doc='publish perception/safety_moving: the safety scan without the static obstacles',
    )
    static_after_sec: float = param(
        1.5,
        min=0.0,
        max=60.0,
        unit='s',
        live=False,
        doc='an obstacle seen in place this long without a break is static',
    )
    appear_window_sec: float = param(
        2.0,
        min=0.0,
        max=60.0,
        unit='s',
        live=False,
        doc='one that appears where free space was seen this recently has appeared: settle_sec',
    )
    settle_sec: float = param(
        3.0,
        min=0.0,
        max=120.0,
        unit='s',
        live=False,
        doc='an obstacle that appeared is static after it was seen in place this long',
    )
    tolerance: float = param(
        0.10,
        min=0.0,
        max=0.5,
        unit='m',
        live=False,
        doc='points this close to an obstacle are the same one (odometry jitter, edges)',
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        if self.settle_sec < self.static_after_sec:
            return ['settle_sec must not be below static_after_sec']
        return []
