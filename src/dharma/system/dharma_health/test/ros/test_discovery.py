"""The in-process ROS tests discover this host only, as in CI."""

from __future__ import annotations

import os


def test_ros_tests_discover_this_host_only():
    """The dev containers share one network: another container on this domain is not heard."""
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'  # foxy, humble
    assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'  # jazzy
