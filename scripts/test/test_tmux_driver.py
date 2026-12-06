"""scripts/tmux: the driver namespace and topics come from the robot file, as in the bringup."""

from __future__ import annotations

from pathlib import Path
import re

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
LAYOUTS = ('robot.yaml', 'sim.yaml')


def layout(name: str) -> dict:
    """Return a tmux layout of scripts/tmux."""
    return yaml.safe_load((ROOT / 'scripts' / 'tmux' / name).read_text())


def commands(data: dict) -> str:
    """Return every pane's shell command and hint of a layout, one per line."""
    out = []
    for window in data['windows']:
        for pane in window.get('panes') or []:
            command = pane.get('shell_command') or ''
            out += [command] if isinstance(command, str) else command
            out.append(pane.get('otherwise', ''))
    return '\n'.join(out)


@pytest.mark.parametrize('name', LAYOUTS)
def test_the_layout_leaves_the_namespace_to_the_robot_file(name):
    # A set ROBOT_NS replaces robot.driver.namespace in every pane.
    assert layout(name)['environment'].get('ROBOT_NS', '') in ('', None)


@pytest.mark.parametrize('name', LAYOUTS)
def test_the_driver_topics_come_from_the_robot_file(name):
    data = layout(name)
    # The driver topics come from the robot file the panes pass as robot_params.
    robot_files = set(re.findall(r'robot_params:=(\S+?)[\s"]', data['setup']))
    assert len(robot_files) == 1, robot_files
    assert f'python3 -m robot_bringup.driver {robot_files.pop()} ' in data['setup']
    text = commands(data)
    assert not re.search(r'/\$\{?ROBOT_NS\}?/', text), 'a topic built from ROBOT_NS'
    for argument, variable in (
        ('cmd_vel_topic', 'DRIVER_CMD_VEL'),
        ('battery_topic', 'DRIVER_NAV_BATTERY'),
        ('odom_topic', 'DRIVER_NAV_ODOM'),
        ('leg_odom_topic', 'DRIVER_LEG_ODOM'),
    ):
        assert f'{argument}:=${variable}' in text, argument


def test_the_robot_driver_starts_in_the_described_namespace():
    assert 'namespace:=$DRIVER_NS' in commands(layout('robot.yaml'))
