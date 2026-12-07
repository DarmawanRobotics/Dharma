"""The perception nodes for the Dharma console (menuconfig of dharma_console)."""

from __future__ import annotations

from dharma_perception.core.aruco import ArucoConfig
from dharma_perception.core.config import PerceptionConfig, ThrottleConfig


def nodes() -> dict:
    """Return every node as launched (names included) with the configurations it declares."""
    configs = {
        'lidar_sector_node': [(PerceptionConfig, '')],
        'apriltag_throttle': [(ThrottleConfig, '')],
        'aruco_detector_node': [(ArucoConfig, '')],
        'apriltag': [],  # apriltag_ros: its parameters are listed as found in the files
    }
    return {
        'package': 'dharma_perception',
        'defaults': ['config/perception_params.yaml'],
        'nodes': [{'node': n, 'section': 'Perception', 'configs': c} for n, c in configs.items()],
    }
