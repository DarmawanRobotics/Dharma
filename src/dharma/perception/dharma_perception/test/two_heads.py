"""A wheel-legged robot with two hemisphere LiDAR heads facing ahead and behind (like the S10)."""

from __future__ import annotations

import math

import numpy as np

from dharma_perception.core.config import PerceptionConfig, VisibilityConfig
from dharma_utils.math import make_transform, quat_from_rpy
from dharma_utils.robot import Body, Footprint, RobotProfile

GUARD = (0.44, 0.53, -0.07, 0.07, 0.30, 0.40)
ROBOT = RobotProfile(
    base_height=0.29,
    footprint=Footprint(front=0.42, rear=0.42, half_width=0.23),
    body=Body(boxes=GUARD),
)
FRONT = make_transform((0.224, 0.0, 0.0), quat_from_rpy(0.0, -math.pi / 2, math.pi))
REAR = make_transform((-0.224, 0.0, 0.0), quat_from_rpy(0.0, -math.pi / 2, 0.0))
HEADS = VisibilityConfig(
    enabled=True,
    heads=('front_lidar_link', 'back_lidar_link'),
    elevation_min_deg=0.0,
    elevation_max_deg=90.0,
    range_min=0.2,
    optical_offset=(0.0, 0.0, 0.044),
)


def config(**visibility) -> PerceptionConfig:
    """Perception with the two heads, level and without the dict memory."""
    from dataclasses import replace

    base = PerceptionConfig()
    return replace(
        base,
        visibility=replace(HEADS, **visibility),
        filter=replace(base.filter, level_source='none'),
    )


def room(radius: float = 3.0, n: int = 4000) -> np.ndarray:
    """Points a round room and the floor give both heads (base_link), the slab left out."""
    a = np.linspace(-math.pi, math.pi, n, endpoint=False)
    wall = np.column_stack((radius * np.cos(a), radius * np.sin(a), np.full(n, 0.0)))
    return wall[np.abs(wall[:, 0]) > 0.27]
