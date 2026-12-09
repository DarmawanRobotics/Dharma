"""A site's charging point: a map pose in <site>/charging_point.json, read tolerantly."""

from __future__ import annotations

from datetime import datetime

from dharma_mapping.core.site_pose import (
    SitePose,
    parse,
    read_site_pose,
    site_pose,
    write_site_pose,
)

__all__ = [
    'CHARGING_POINT_FILE',
    'ChargingPoint',
    'charging_point',
    'parse',
    'read_charging_point',
    'write_charging_point',
]

CHARGING_POINT_FILE = 'charging_point.json'
ChargingPoint = SitePose  # where docking turns to the dock and starts the robot's charging


def charging_point(x, y, yaw) -> ChargingPoint | None:
    """Return the point of three finite numbers (yaw wrapped to +-pi), else None."""
    return site_pose(x, y, yaw)


def read_charging_point(path: str) -> tuple[ChargingPoint | None, str]:
    """Return (the point or None, a problem); a missing file is no point and no problem."""
    return read_site_pose(path, CHARGING_POINT_FILE)


def write_charging_point(path: str, point: ChargingPoint, marked: datetime | None = None):
    """Write the point atomically (the previous file kept as .bak); OSError when it cannot."""
    write_site_pose(path, point, marked)
