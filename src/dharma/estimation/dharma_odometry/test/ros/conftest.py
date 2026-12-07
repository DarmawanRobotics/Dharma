"""Fixture of the launch tests: the launch file as a module."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
LAUNCH_FILE = ROOT / 'launch' / 'odometry.launch.py'


@pytest.fixture
def launch_module(monkeypatch):
    """The launch file as a module, reading config/ from the source tree."""
    spec = importlib.util.spec_from_file_location('odometry_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'config_file', lambda name: str(ROOT / 'config' / name))
    monkeypatch.setattr(module, 'get_package_prefix', lambda _: '/opt/odo')
    return module
