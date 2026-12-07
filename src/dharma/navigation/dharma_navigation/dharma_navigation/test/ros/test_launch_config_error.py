"""S1: a launch with an empty robot profile stops with an error that names the fields."""

from __future__ import annotations

import os
from pathlib import Path
import re
import signal
import subprocess

import pytest

from dharma_utils.config import ConfigError
from dharma_utils.robot import MEASURED

ROOT = Path(__file__).resolve().parents[2]
END_WITHIN_SEC = 30.0


def launch_until_it_ends(arguments: list) -> tuple:
    """Run ros2 launch; return (ended, output). A launch still running at the end is killed."""
    command = ['ros2', 'launch', str(ROOT / 'launch' / 'navigation.launch.py'), *arguments]
    proc = subprocess.Popen(
        command,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    try:
        output, _ = proc.communicate(timeout=END_WITHIN_SEC)
        return True, output
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            output, _ = proc.communicate(timeout=10.0)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            output, _ = proc.communicate()
        return False, output


def test_a_launch_with_an_empty_robot_profile_stops_and_names_the_fields(tmp_path):
    empty = tmp_path / 'robot.yaml'
    empty.write_text('')
    ended, output = launch_until_it_ends([f'robot_params:={empty}', 'docking:=true'])
    assert ended, 'the launch kept respawning the moving nodes:\n' + output[-2000:]
    for name in MEASURED:
        assert f'robot.{name}:' in output
    for node in ('path_follower_node', 'docking_node'):
        started = re.findall(rf'\[{node}-\d+\]: process started', output)
        assert len(started) <= 1, f'{node}: a configuration error must not respawn'


def test_a_configuration_error_at_start_exits_with_its_own_code():
    from dharma_navigation.utils.startup import EXIT_CONFIG, run_or_exit

    def factory():
        raise ConfigError('robot.footprint.front: not set')

    with pytest.raises(SystemExit) as stop:
        run_or_exit(factory)
    assert stop.value.code == EXIT_CONFIG
