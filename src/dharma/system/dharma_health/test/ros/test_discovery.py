"""The in-process ROS tests discover this host only, as in CI."""

from __future__ import annotations

import os
from pathlib import Path
import runpy

CONFTEST = Path(__file__).with_name('conftest.py')


def test_conftest_makes_discovery_local_from_a_network_wide_environment(monkeypatch):
    """The dev containers share one network: conftest.py makes discovery local, not the CI env."""
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '0')  # foxy, humble
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SUBNET')  # jazzy
    runpy.run_path(str(CONFTEST))
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
