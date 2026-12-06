"""The driver topics of a robot file, also as shell assignments for the tmux layouts."""

from __future__ import annotations

from pathlib import Path
import shlex

import pytest
import yaml

from robot_bringup import bringup, driver

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / 'test' / 'unit' / 'data'


def assignments(text: str) -> dict:
    """Return the NAME=value lines of the shell output as a dict."""
    return dict(line.split('=', 1) for line in shlex.split(text, comments=True))


def test_the_template_gives_the_previous_topics():
    values = assignments(driver.shell(str(ROOT / 'config' / 'robot.yaml')))
    assert values == {
        'DRIVER_NS': 'robot',
        'DRIVER_CMD_VEL': '/robot/cmd_vel',
        'DRIVER_LEG_ODOM': '/robot/odom',
        'DRIVER_NAV_ODOM': '/robot/odom',
        'DRIVER_NAV_BATTERY': '/robot/battery',
    }


def test_a_set_robot_ns_replaces_the_described_namespace():
    values = assignments(driver.shell(str(ROOT / 'config' / 'robot.yaml'), 'r2'))
    assert (values['DRIVER_NS'], values['DRIVER_CMD_VEL']) == ('r2', '/r2/cmd_vel')


def test_no_namespace_and_no_battery():
    values = assignments(driver.shell(str(DATA / 'livox3.yaml')))
    assert values['DRIVER_NS'] == ''
    assert values['DRIVER_CMD_VEL'] == '/cmd_vel'
    assert values['DRIVER_LEG_ODOM'] == '/wheel/odom'
    assert values['DRIVER_NAV_BATTERY'] == '/_none/battery'  # never the root /battery


def test_an_empty_command_topic_is_an_error(tmp_path, capsys):
    data = bringup.load_params(str(ROOT / 'config' / 'robot.yaml'))
    data['/**']['ros__parameters']['robot']['driver']['cmd_vel_topic'] = ''
    robot = tmp_path / 'robot.yaml'
    robot.write_text(yaml.safe_dump(data))
    with pytest.raises(bringup.BringupError, match=r'robot\.driver\.cmd_vel_topic'):
        driver.shell(str(robot))
    assert driver.main([str(robot)]) == 1
    assert 'robot.driver.cmd_vel_topic' in capsys.readouterr().err
