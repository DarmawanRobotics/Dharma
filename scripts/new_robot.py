#!/usr/bin/env python3
"""Write a robot config folder: a copy of robots/example with the driver namespace set."""

# scripts/new_robot.py <name> --namespace <ns> [--out DIR] [--example DIR]
# Writes DIR/<name> (default: ./<name>) with robot.yaml, bringup.yaml, stack.yaml and sim.yaml of
# the example, robot.driver.namespace of robot.yaml set to <ns>, and sites/ (the example's, else an
# empty one with a .gitkeep so git keeps it). Then measure the
# robot and fill in robot.yaml (scripts/check_robot.py names what is missing), and start it:
#   ros2 launch dharma_bringup robot.launch.py config:=DIR/<name>
# The folder belongs in the robot config repository (dharma_robots), not in the hub.
# Python 3.8 and PyYAML, no ROS workspace needed.

from __future__ import annotations

import argparse
from pathlib import Path
import re
import shutil
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = ROOT / 'robots' / 'example'
NAME_RE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.-]*$')
NAMESPACE_RE = re.compile(r'^[A-Za-z][A-Za-z0-9_]*$')
# the namespace line of the driver block: robot.driver.namespace
DRIVER_NAMESPACE = re.compile(r'(?m)^(?P<key>[ \t]+namespace:)[ \t]*[^#\n]*?(?P<note>[ \t]*#.*)?$')
SKIP = shutil.ignore_patterns('__pycache__', '*.pyc', '.git')


class RobotError(ValueError):
    """The arguments or the example do not allow the folder."""


def validate(name: str, namespace: str) -> list[str]:
    """Return every problem with the name and the namespace."""
    problems = []
    if not NAME_RE.match(name):
        problems.append(f'name {name!r}: one folder name (letters, digits, _ . -), e.g. m20_unit3')
    if not NAMESPACE_RE.match(namespace):
        problems.append(f'--namespace {namespace!r}: one ROS namespace segment, e.g. m20')
    return problems


def driver_namespace(text: str) -> str | None:
    """Return robot.driver.namespace of a robot.yaml text, None when it has none."""
    data = yaml.safe_load(text) or {}
    robot = data.get('/**', {}).get('ros__parameters', {}).get('robot', {})
    driver = robot.get('driver') if isinstance(robot, dict) else None
    return driver.get('namespace') if isinstance(driver, dict) else None


def set_namespace(text: str, namespace: str) -> str:
    """Return robot.yaml text with robot.driver.namespace set, comments kept."""
    matches = list(DRIVER_NAMESPACE.finditer(text))
    if len(matches) != 1:
        raise RobotError(f'robot.yaml: {len(matches)} namespace lines, expected the driver one')
    match = matches[0]
    line = f'{match.group("key")} {namespace}{match.group("note") or ""}'
    out = text[: match.start()] + line + text[match.end() :]
    if driver_namespace(out) != namespace:
        raise RobotError('robot.yaml: the namespace line is not robot.driver.namespace')
    return out


def new_robot(name: str, namespace: str, out: Path, example: Path = EXAMPLE) -> Path:
    """Write out/<name> from the example folder and return its path."""
    problems = validate(name, namespace)
    if problems:
        raise RobotError('; '.join(problems))
    if not (example / 'robot.yaml').is_file():
        raise RobotError(f'{example}: no robot.yaml (the example robot config folder)')
    target = out / name
    if target.exists():
        raise RobotError(f'{target}: exists already')
    robot_file = set_namespace((example / 'robot.yaml').read_text(encoding='utf-8'), namespace)
    out.mkdir(parents=True, exist_ok=True)
    shutil.copytree(str(example), str(target), ignore=SKIP)
    (target / 'robot.yaml').write_text(robot_file, encoding='utf-8')
    sites = target / 'sites'
    if not sites.is_dir():
        sites.mkdir()
        (sites / '.gitkeep').write_text('')
    return target


def main(argv: list[str] | None = None) -> int:
    """Parse the arguments and write the folder."""
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog='then: fill in robot.yaml, scripts/check_robot.py <folder>, '
        'ros2 launch dharma_bringup robot.launch.py config:=<folder>',
    )
    parser.add_argument('name', help='the folder name, e.g. m20_unit3')
    parser.add_argument('--namespace', required=True, help='robot driver namespace, e.g. m20')
    parser.add_argument('--out', default='.', help='where the folder goes (default: .)')
    parser.add_argument(
        '--example', default=str(EXAMPLE), help='the folder to copy (default: robots/example)'
    )
    args = parser.parse_args(argv)
    try:
        target = new_robot(args.name, args.namespace, Path(args.out), Path(args.example))
    except RobotError as error:
        parser.error(str(error))
    print(f'{target}: written (robot.driver.namespace: {args.namespace})')
    print(f'next: measure the robot, fill in {target / "robot.yaml"}, then')
    print(f'  {Path(__file__).parent / "check_robot.py"} {target}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
