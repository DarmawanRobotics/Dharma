"""Discover this host only, as CI does: the dev containers share one network and domain IDs."""

from __future__ import annotations

import os

# Set before any test creates a ROS context; the launched processes inherit it.
os.environ['ROS_LOCALHOST_ONLY'] = '1'  # foxy, humble
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'  # jazzy
