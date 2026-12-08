#!/usr/bin/env python3
"""Check a robot config folder: exit 0 when it has no problem, else exit 1 and name them."""

# scripts/check_robot.py <folder> [<folder> ...] [--strict] [--structural]
# With the stack built and sourced (dharma_bringup importable) the check is the one of the
# launch (dharma_bringup.check.check_folder). Without ROS, e.g. in the CI of the robot config
# repository, it checks what plain Python can: robot.yaml is there, every file parses, and the
# robot block holds a driver, numbers where it is measured and the LiDAR and odometry fields.
# Pending fields (not measured yet, an unnamed LiDAR, the odometry of an external estimator)
# are listed but pass unless --strict: robot.launch.py stops on them and names them.
# Python 3.8 and PyYAML.

from __future__ import annotations

import argparse
import math
from pathlib import Path
import re
import sys

import yaml

REQUIRED_FILES = ('robot.yaml',)  # the robot launch reads the others when the folder has them
OPTIONAL_FILES = ('bringup.yaml', 'stack.yaml', 'sim.yaml')
WILDCARD = '/**'
# dharma_utils.robot.MEASURED: the fields a node that moves the robot needs measured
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
MAY_BE_ZERO = ('limits.max_vy',)  # diff: no lateral motion
KINEMATICS = ('omni', 'diff')
ODOMETRY_MODES = ('bridge', 'tf', 'topic')
CMD_VEL_TYPES = ('twist', 'twist_stamped')
NAMESPACE_RE = re.compile(r'^[A-Za-z][A-Za-z0-9_]*(/[A-Za-z][A-Za-z0-9_]*)*$')


def ros_check():
    """Return dharma_bringup.check's (check_folder, pending), None without a built stack."""
    try:
        from dharma_bringup.check import check_folder, pending
    except ImportError:
        return None
    return check_folder, pending


def get(tree: dict, dotted: str):
    """Return tree[a][b] for 'a.b', None when a level is missing."""
    node = tree
    for key in dotted.split('.'):
        if not isinstance(node, dict):
            return None
        node = node.get(key)
    return node


def number(value) -> bool:
    """Return True for a finite int or float (a bool is no number here)."""
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def load(path: Path, problems: list) -> dict | None:
    """Return the YAML mapping of a file, None (and a problem) when it does not parse."""
    try:
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
    except (OSError, yaml.YAMLError) as error:
        problems.append(f'{path.name}: does not parse: {error}'.splitlines()[0])
        return None
    if data is None:
        return {}
    if not isinstance(data, dict):
        problems.append(f'{path.name}: not a mapping')
        return None
    return data


def check_measured(robot: dict) -> tuple[list[str], list[str]]:
    """Return (problems, pending) of the measured fields: pending are the unset ones."""
    problems = []
    pending = [f'robot.{name}' for name in MEASURED if get(robot, name) is None]
    for name in MEASURED:
        value = get(robot, name)
        if value is None:
            continue
        if not number(value):
            problems.append(f'robot.yaml: robot.{name} is {value!r}, not a number')
        elif value < 0 or (value == 0 and name not in MAY_BE_ZERO):
            problems.append(f'robot.yaml: robot.{name} is {value}, must be above 0')
    if robot.get('kinematics') == 'diff' and get(robot, 'limits.max_vy') not in (None, 0, 0.0):
        problems.append('robot.yaml: robot.limits.max_vy must be 0 for diff kinematics')
    return problems, pending


def check_driver(robot: dict) -> list[str]:
    """Return the problems of robot.kinematics and robot.driver."""
    problems = []
    kinematics = robot.get('kinematics', 'omni')
    if kinematics not in KINEMATICS:
        problems.append(f'robot.yaml: robot.kinematics {kinematics!r}: one of {KINEMATICS}')
    driver = robot.get('driver')
    driver = driver if isinstance(driver, dict) else {}
    namespace = driver.get('namespace')  # none or empty: the driver runs without one
    name = namespace.strip('/') if isinstance(namespace, str) else namespace
    if name not in (None, '') and not (isinstance(name, str) and NAMESPACE_RE.match(name)):
        problems.append(f'robot.yaml: robot.driver.namespace {namespace!r}: a ROS namespace')
    cmd_vel = driver.get('cmd_vel_topic', 'cmd_vel')  # unset: the default of the stack
    if not isinstance(cmd_vel, str) or not cmd_vel.strip():
        problems.append("robot.yaml: robot.driver.cmd_vel_topic is empty: the driver's topic")
    cmd_vel_type = driver.get('cmd_vel_type', 'twist')
    if cmd_vel_type not in CMD_VEL_TYPES:
        problems.append(
            f'robot.yaml: robot.driver.cmd_vel_type {cmd_vel_type!r}: one of {CMD_VEL_TYPES}'
        )
    return problems


def check_lidars(robot: dict) -> tuple[list[str], list[str]]:
    """Return (problems, pending) of the LiDARs: pending are an unnamed one, its topic, frame."""
    lidars = [n for n in get(robot, 'sensors.lidars') or [] if n]
    if not lidars:
        return [], ['robot.sensors.lidars']  # the robot launch stops, naming it
    if len(lidars) > 1:
        names = ', '.join(str(n) for n in lidars)
        return [
            f'robot.yaml: robot.sensors.lidars [{names}]: the stack reads one LiDAR; merge '
            'the clouds into one topic on the robot side'
        ], []
    pending = [
        f'robot.sensors.lidar.{name}.{field}'
        for name in lidars
        for field in ('topic', 'frame')
        if not get(robot, f'sensors.lidar.{name}.{field}')
    ]
    return [], pending


def check_odometry(robot: dict) -> tuple[list[str], list[str]]:
    """Return (problems, pending) of robot.odometry for an estimator outside the stack."""
    odometry = robot.get('odometry')
    odometry = odometry if isinstance(odometry, dict) else {}
    method = odometry.get('method') or 'external'
    mode = odometry.get('mode') or 'bridge'
    if mode not in ODOMETRY_MODES:
        return [f'robot.yaml: robot.odometry.mode {mode!r}: one of {ODOMETRY_MODES}'], []
    if method != 'external' or odometry.get('watch', True) is False:
        return [], []  # a preset writes what its estimator publishes; watch: false opts out
    missing = []
    if not odometry.get('topic') and not get(robot, 'driver.odom_topic'):
        missing.append('topic')
    if mode == 'bridge':
        missing += [n for n in ('world_frame', 'body_frame') if not odometry.get(n)]
    rate = odometry.get('rate_hz') or 0.0
    if not number(rate):
        return [f'robot.yaml: robot.odometry.rate_hz is {rate!r}, not a number'], []
    if rate <= 0:
        missing.append('rate_hz')
    return [], [f'robot.odometry.{n}' for n in missing]


def check_robot_file(data: dict) -> tuple[list[str], list[str]]:
    """Return (problems, pending) of a parsed robot.yaml; pending: the fields to write in."""
    robot = get(data, f'{WILDCARD}.ros__parameters.robot')
    if not isinstance(robot, dict):
        return [f"robot.yaml: no robot block under '{WILDCARD}': ros__parameters: robot:"], []
    problems = check_driver(robot)
    pending = []
    for part in (check_lidars, check_measured, check_odometry):
        found, todo = part(robot)
        problems += found
        pending += todo
    return problems, pending


def structural_check(folder: Path) -> tuple[list[str], list[str]]:
    """Return (problems, pending) that plain Python finds in a robot config folder."""
    if not folder.is_dir():
        return [f'{folder}: not a folder'], []
    problems = [f'{name}: missing' for name in REQUIRED_FILES if not (folder / name).is_file()]
    parsed = {}
    for name in REQUIRED_FILES + OPTIONAL_FILES:
        if (folder / name).is_file():
            parsed[name] = load(folder / name, problems)
    if (folder / 'sites').exists() and not (folder / 'sites').is_dir():
        problems.append('sites: not a folder')
    if parsed.get('robot.yaml') is None:
        return problems, []
    found, pending = check_robot_file(parsed['robot.yaml'])
    return problems + found, pending


def check(folder: Path, strict: bool = False, structural: bool = False):
    """Return (which check ran, the problems, the pending fields) of the folder."""
    # strict: the pending fields count as problems (a robot ready to run)
    ros = None if structural else ros_check()
    if ros is None:
        problems, pending = structural_check(folder)
        kind = 'structural'
    else:
        check_folder, ros_pending = ros
        problems = list(check_folder(str(folder)))
        pending = list(ros_pending(str(folder))) if folder.is_dir() else []
        kind = 'dharma_bringup'
    if strict:
        problems += [f'robot.yaml: {name} is not set' for name in pending]
        pending = []
    return kind, problems, pending


def main(argv: list[str] | None = None) -> int:
    """Check every folder; exit 1 when one has a problem."""
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog='pending: fields still to write in (measure the robot, name its LiDAR and '
        'odometry); the robot launch stops on them, the check passes unless --strict',
    )
    parser.add_argument('folders', nargs='+', type=Path, help='robot config folder(s)')
    parser.add_argument(
        '--strict', action='store_true', help='pending fields count as problems (ready to run)'
    )
    parser.add_argument(
        '--structural',
        action='store_true',
        help='the plain Python checks only, even when dharma_bringup is importable',
    )
    args = parser.parse_args(argv)
    failed = 0
    for folder in args.folders:
        kind, problems, pending = check(folder, args.strict, args.structural)
        if problems:
            failed += 1
            print(f'{folder}: {len(problems)} problem(s) ({kind} check)')
        else:
            print(f'{folder}: ok ({kind} check)')
        for problem in problems:
            print(f'  {problem}')
        if pending:
            print(f'  pending: {", ".join(pending)}')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
