"""A site's docked pose: the robot's map pose resting on its charging pile (dock_pose.json)."""

from __future__ import annotations

from datetime import datetime
import os

from dharma_mapping.core.map_io import BAK
from dharma_mapping.core.site_pose import SitePose, read_site_pose, write_site_pose

DOCK_POSE_FILE = 'dock_pose.json'


def read_dock_pose(path: str) -> tuple[SitePose | None, str]:
    """Return (the docked pose or None, a problem); a missing file is no pose and no problem."""
    return read_site_pose(path, DOCK_POSE_FILE)


def write_dock_pose(path: str, pose: SitePose, marked: datetime | None = None):
    """Write the docked pose atomically (the previous file kept as .bak); OSError if it cannot."""
    write_site_pose(path, pose, marked)


def clear_dock_pose(path: str) -> bool:
    """Move the docked pose to dock_pose.json.bak; False without a file (OSError raises)."""
    try:
        os.replace(path, path + BAK)
    except FileNotFoundError:
        return False
    return True
