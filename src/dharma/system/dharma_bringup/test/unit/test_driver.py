"""The driver namespace and topics of a robot file as the launch uses them (no ROS)."""

from __future__ import annotations

from pathlib import Path

import pytest

from dharma_bringup import bringup, driver, stack
from dharma_utils.robot import Driver

DATA = Path(__file__).resolve().parent / 'data'


def described(name: str) -> Driver:
    return bringup.robot_description(str(DATA / f'{name}.yaml'))[0].driver


def test_the_namespace_argument_is_empty_by_default():
    # Empty: robot.driver.namespace of the robot file.
    assert stack.Options.robot_ns == ''
    assert stack.Options.odometry == ''


def test_relative_topics_follow_the_namespace():
    ns, wired = driver.topics('', described('airy2'))
    assert ns == 'robot'
    assert wired == stack.Wired('/robot/cmd_vel', '/robot/odom', '/robot/battery')
    ns, wired = driver.topics('/r2/', described('airy2'))  # a set robot_ns replaces it
    assert (ns, wired.cmd_vel_topic, wired.battery_topic) == ('r2', '/r2/cmd_vel', '/r2/battery')


def test_no_namespace_absolute_topics_and_no_battery():
    ns, wired = driver.topics('', described('livox3'))
    assert ns == ''
    assert wired == stack.Wired('/cmd_vel', '/wheel/odom', '')


def test_an_empty_command_topic_is_an_error():
    with pytest.raises(bringup.BringupError, match=r'robot\.driver\.cmd_vel_topic'):
        driver.topics('', Driver(cmd_vel_topic=''))
