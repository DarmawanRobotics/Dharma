"""The launch follows the robot file: sensors, odometry, driver topics and namespace."""

from __future__ import annotations

import pytest
from wiring_helpers import DATA, notes, robot, serve

from dharma_bringup import launch_utils


@pytest.fixture(autouse=True)
def packages(tmp_path, monkeypatch):
    """Serve the stub product and stub packages; the caller's environment is ignored."""
    for variable, _, _ in launch_utils.ARGUMENTS.values():
        if variable:
            monkeypatch.delenv(variable, raising=False)
    monkeypatch.setattr(launch_utils, 'share', serve(tmp_path))
    return tmp_path


def test_the_start_line_names_the_lidar_and_the_described_odometry():
    line = notes(robot())[0]
    assert 'lidars main' in line and 'described odometry fast_lio' in line, line


def test_robot_file_facts_the_launch_does_not_use_are_flagged():
    lines = notes(robot(robot_params=str(DATA / 'livox3.yaml'), robot_ns='robot'))
    assert any('robot.driver.namespace ""' in n and 'robot_ns:=robot' in n for n in lines), lines
    assert not [n for n in lines if 'cmd_vel_type' in n], lines  # the mux publishes either type
    assert any('"bringup" run: not used yet' in n for n in lines), lines
    assert not [n for n in notes(robot()) if 'robot file' in n]
