"""The template's robot file and the Robot Profile guide name the fields that must be measured."""

from __future__ import annotations

from pathlib import Path
import re

import yaml

ROOT = Path(__file__).resolve().parents[2]
ROBOT = ROOT / 'src' / 'robot_bringup' / 'config' / 'robot.yaml'
GUIDE = (ROOT / 'docs' / 'guide' / 'Robot-Profile.md').read_text(encoding='utf-8')
MEASURED = (
    'base_height',
    'footprint.front',
    'footprint.rear',
    'footprint.half_width',
    'limits.max_vx',
    'limits.max_vy',
    'limits.max_wz',
    'limits.max_accel',
    'limits.max_decel',
    'limits.max_yaw_accel',
    'limits.reaction_time',
)
BRAKING = ('max_decel', 'max_yaw_accel', 'reaction_time')


def commented_lines(text: str) -> dict[str, str]:
    """Return each commented-out '# key: # note' line of the robot block by its key."""
    return {m.group(1): m.group(0) for m in re.finditer(r'(?m)^ +# +(\w+):.*$', text)}


def section(text: str, heading: str) -> str:
    """Return the body of a '## heading' section of the guide."""
    match = re.search(rf'(?ms)^## {re.escape(heading)}\n(.*?)(?=^## |\Z)', text)
    assert match, f'no "## {heading}" section'
    return match.group(1)


def test_the_robot_file_sets_no_measured_field():
    robot = yaml.safe_load(ROBOT.read_text(encoding='utf-8'))['/**']['ros__parameters']['robot']
    for name in MEASURED:
        value = robot
        for key in name.split('.'):
            value = value.get(key, {}) if isinstance(value, dict) else {}
        assert value == {}, name


def test_every_measured_field_is_named_and_marked_in_the_robot_file():
    lines = commented_lines(ROBOT.read_text(encoding='utf-8'))
    for name in MEASURED:
        assert '# measured' in lines[name.split('.')[-1]], name


def test_the_braking_fields_point_to_the_brake_test():
    text = ROBOT.read_text(encoding='utf-8')
    lines = commented_lines(text)
    for name in BRAKING:
        assert 'brake test' in lines[name], name
    assert 'scripts/brake_test.py' in text


def test_the_guide_names_the_required_fields_and_what_a_missing_one_does():
    required = section(GUIDE, 'Required fields')
    for name in MEASURED:
        assert f'`robot.{name}`' in required, name
    assert 'the bringup does not launch' in required
    assert 'names every missing field' in required
    assert 'template has no value for them' in required
    assert 'simulated robot of dharma_sim' in required


def test_the_guide_says_the_nodes_that_move_the_robot_refuse_a_missing_field():
    required = section(GUIDE, 'Required fields')
    # dharma_navigation #19: declare_robot(measured=True) in the nodes that command motion.
    for node in ('control_mux_node', 'path_follower_node', 'docking_node'):
        assert f'`{node}`' in required, node
    assert 'does not start' in required
    assert 'still takes the package default' not in required
    # lidar_sector_node takes the placeholder body for its self-mask and height band, and the mux
    # gates on its scan, so the guide names it and does not promise a measured body at the mux.
    assert '`lidar_sector_node`' in required
    assert 'which has the measured body' not in required


def test_the_docs_say_the_robot_launch_needs_its_one_lidar():
    # wiring.check stops robot.launch.py without a LiDAR; robot_description stops several.
    guide = section(GUIDE, 'Sensors, odometry and driver')
    row = next(line for line in guide.splitlines() if line.startswith('| `sensors.lidars`'))
    assert '[""]' not in row and 'none or several stop it' in row, row
    assert 'on `robot.launch.py` none stops it too' in guide
    comment = ROBOT.read_text(encoding='utf-8')
    assert 'No sensor: [""]' not in comment
    assert 'none stops robot.launch.py' in comment
    readme = (ROOT / 'src' / 'robot_bringup' / 'README.md').read_text(encoding='utf-8')
    assert 'lists no LiDAR or more than one, stops the launch' in readme


def test_the_robot_file_has_no_urdf_field():
    # Owner decision 'One LiDAR input': the robot model (URDF and TF) is the robot's or vendor's
    # job, so the bringup section has no urdf field (sensors.md H5 dropped).
    rules = ' '.join(section(GUIDE, 'Sensors, odometry and driver').split())
    assert 'holds `launch` and `run` (lists of strings) only' not in rules
    # dharma_bringup #15 drops urdf from BRINGUP_KEYS: the field stops the launch.
    assert (
        'a `urdf` field stops the launch, which says it was dropped (dharma_bringup #15' in rules
    )
    assert 'still accepted' not in rules
    frames = ' '.join(section(GUIDE, 'Frames').split())
    assert "the robot's or vendor's job" in frames
    assert 'names no URDF file' in frames
    assert 'urdf' not in ROBOT.read_text(encoding='utf-8').lower()
    changelog = ' '.join((ROOT / 'CHANGELOG.md').read_text(encoding='utf-8').split())
    assert 'other than `urdf` (a string), `launch` and `run`' not in changelog
    assert 'still accepts it' not in changelog
    assert 'so a `bringup.urdf` stops the launch, naming it (dharma_bringup #15)' in changelog


def test_the_guide_says_vendor_packages_start_outside_the_stack():
    # Owner decision 'Vendor packages' (2026-12-07): the vendor's driver, LiDAR driver and
    # URDF/TF live in their own workspace and start outside the stack; bringup.launch and
    # bringup.run are dropped, robot_driver stays optional.
    vendor = ' '.join(section(GUIDE, 'Vendor packages').split())
    assert 'their own workspace' in vendor
    assert 'started outside the Dharma stack' in vendor
    assert '`bringup.launch` and `bringup.run` are dropped' in vendor
    assert '`robot_driver`' in vendor
    rules = ' '.join(section(GUIDE, 'Sensors, odometry and driver').split())
    assert 'which no launch reads yet' not in rules
    assert '[Vendor packages](#vendor-packages)' in rules
    template = (ROOT / 'docs' / 'guide' / 'New-Product-from-Template.md').read_text('utf-8')
    driver = ' '.join(section(template, '4. Connect the driver').split())
    assert 'their own workspace' in driver
    assert 'Robot-Profile.md#vendor-packages' in driver


def test_the_docs_say_dharma_bringup_14_stops_on_the_vendor_lists():
    # dharma_bringup #14: a set bringup.launch or bringup.run stops the launch, naming it, and
    # the bringup section takes no parameter at all (#15 dropped urdf).
    vendor = ' '.join(section(GUIDE, 'Vendor packages').split())
    assert 'Until dharma_bringup removes them' not in vendor
    assert 'a set one stops the launch, naming it (dharma_bringup #14)' in vendor
    rules = ' '.join(section(GUIDE, 'Sensors, odometry and driver').split())
    assert 'for launch-only facts, a `bringup` section' not in rules
    assert 'which no launch reads' not in rules
    assert 'The `bringup` section takes no parameter' in rules
    changelog = ' '.join((ROOT / 'CHANGELOG.md').read_text(encoding='utf-8').split())
    assert 'are not started yet' not in changelog
    assert 'lists `launch` and `run` as the only `bringup` fields' not in changelog
    assert 'any parameter in `bringup` (dharma_bringup #14 and #15 dropped' in changelog
