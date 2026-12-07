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
    assert 'holds `launch` and `run` (lists of strings) only' in rules
    # dharma_bringup still accepts the field (BRINGUP_KEYS): the guide must not claim a check
    # the launch does not do.
    assert '`urdf` field (a string) is still accepted, unused, and the launch warns' in rules
    assert 'until dharma_bringup drops it' in rules
    frames = ' '.join(section(GUIDE, 'Frames').split())
    assert "the robot's or vendor's job" in frames
    assert 'names no URDF file' in frames
    assert 'urdf' not in ROBOT.read_text(encoding='utf-8').lower()
    changelog = ' '.join((ROOT / 'CHANGELOG.md').read_text(encoding='utf-8').split())
    assert 'other than `urdf` (a string), `launch` and `run`' in changelog
    assert 'drops the field in dharma_bringup' not in changelog
    assert 'dharma_bringup still accepts it, unused, and warns when it is set' in changelog
