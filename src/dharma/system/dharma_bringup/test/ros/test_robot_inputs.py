"""The launch follows the robot file: sensors, odometry, driver topics and namespace."""

from __future__ import annotations

import pytest
from stub_product import STUB
from wiring_helpers import (
    DATA,
    ROBOT,
    health,
    include_arguments,
    notes,
    robot,
    serve,
    sim,
)
import yaml

from dharma_bringup import bringup, launch_utils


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


def test_driver_topics_follow_the_robot_file():
    # livox3: namespace "", /cmd_vel, /wheel/odom, no battery
    actions = robot(robot_params=str(DATA / 'livox3.yaml'))
    assert include_arguments(actions, 'dharma_control')['cmd_vel_topic'] == '/cmd_vel'
    navigation = include_arguments(actions, 'dharma_navigation')
    assert navigation['odom_topic'] == '/wheel/odom'
    assert navigation['battery_topic'] == '/_none/battery'  # a hidden topic, never /battery
    assert include_arguments(actions, 'dharma_odometry')['leg_odom_topic'] == '/wheel/odom'
    assert not [t for t in health(actions)['sensors']['topics'] if 'battery' in t]
    assert 'ns /, ' in notes(actions)[0]  # no namespace


def test_an_empty_driver_command_topic_stops_the_launch(tmp_path):
    # control.launch.py would publish cmd_vel in its own namespace (/cmd_vel) without a word
    data = bringup.load_params(str(ROBOT))
    data['/**']['ros__parameters']['robot']['driver']['cmd_vel_topic'] = ''
    path = tmp_path / 'robot.yaml'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(bringup.BringupError, match=r'robot\.driver\.cmd_vel_topic'):
        robot(robot_params=str(path))


def test_the_driver_gets_an_empty_namespace_too(packages):
    # Dropped, the driver launch would fall back to its own default namespace (often robot).
    driver = packages / 'share' / 'my_driver' / 'launch' / 'bringup.launch.py'
    driver.parent.mkdir(parents=True, exist_ok=True)
    driver.write_text(STUB)
    actions = robot(robot_driver='my_driver', robot_params=str(DATA / 'livox3.yaml'))
    assert include_arguments(actions, 'my_driver')['namespace'] == ''
    actions = robot(robot_driver='my_driver', robot_ns='fleet/r1')
    assert include_arguments(actions, 'my_driver')['namespace'] == 'fleet/r1'


def test_nodes_read_the_namespace_of_robot_ns():
    # Health's driver check and the simulator read robot.driver from robot_params.
    for launch, packages in ((robot, ()), (sim, ('dharma_sim',))):
        actions = launch(robot_ns='fleet/r1')
        for package in ('dharma_health', 'dharma_control', *packages):
            robot_params = include_arguments(actions, package)['robot_params']
            described = bringup.load_params(robot_params)['/**']['ros__parameters']['robot']
            assert described['driver']['namespace'] == 'fleet/r1', (launch, package)
        assert any('robot_ns:=fleet/r1' in n for n in notes(actions))  # still named
