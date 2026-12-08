"""scripts/check_robot.py: the plain Python check of a robot config folder."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import subprocess
import sys

import pytest
from robot_folder import example, measured, robot_block, write_robot

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / 'scripts' / 'check_robot.py'
SPEC = importlib.util.spec_from_file_location('check_robot', SCRIPT)
check = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = check
SPEC.loader.exec_module(check)
HUB_EXAMPLE = ROOT / 'robots' / 'example'


def structural(folder: Path) -> tuple[list[str], list[str]]:
    return check.structural_check(folder)


def test_a_measured_folder_has_no_problem_and_nothing_pending(tmp_path):
    assert structural(measured(tmp_path)) == ([], [])


def test_the_example_has_no_problem_and_names_what_is_pending(tmp_path):
    problems, pending = structural(example(tmp_path))
    assert problems == []
    assert pending[:2] == ['robot.sensors.lidar.main.topic', 'robot.sensors.lidar.main.frame']
    assert {f'robot.{name}' for name in check.MEASURED} <= set(pending)
    assert pending[-3:] == [
        'robot.odometry.world_frame', 'robot.odometry.body_frame', 'robot.odometry.rate_hz',
    ]  # fmt: skip


def test_strict_counts_the_pending_fields(tmp_path):
    folder = example(tmp_path)
    kind, problems, pending = check.check(folder, strict=True, structural=True)
    assert kind == 'structural' and pending == []
    assert 'robot.yaml: robot.limits.max_decel is not set' in problems
    assert check.check(measured(tmp_path / 'm'), strict=True, structural=True)[1] == []


def test_missing_and_broken_files(tmp_path):
    folder = measured(tmp_path)
    (folder / 'stack.yaml').write_text('a: [\n')
    (folder / 'sim.yaml').write_text('- a list\n')
    problems, _ = structural(folder)
    assert [p.split(':')[0] for p in problems] == ['stack.yaml', 'sim.yaml']
    (folder / 'robot.yaml').unlink()
    assert structural(folder)[0][0] == 'robot.yaml: missing'
    assert structural(tmp_path / 'nowhere')[0] == [f'{tmp_path / "nowhere"}: not a folder']


@pytest.mark.parametrize(
    ('change', 'problem'),
    [
        ({'kinematics': 'legged'}, 'robot.kinematics'),
        ({'driver': {'namespace': '1x', 'cmd_vel_topic': 'cmd_vel'}}, 'driver.namespace'),
        ({'driver': {'namespace': 'm20', 'cmd_vel_topic': ''}}, 'cmd_vel_topic is empty'),
        ({'driver': {'namespace': 'm20/', 'cmd_vel_topic': None}}, 'cmd_vel_topic is empty'),
        ({'driver': {'namespace': 'a//b'}}, 'driver.namespace'),
        ({'driver': {'namespace': 'm20', 'cmd_vel_topic': 'c', 'cmd_vel_type': 'x'}}, 'type'),
        ({'base_height': 'tall'}, 'not a number'),
        ({'base_height': 0}, 'must be above 0'),
        ({'kinematics': 'diff'}, 'max_vy must be 0'),
        ({'sensors': {'lidars': ['front', 'rear']}}, 'the stack reads one LiDAR'),
        ({'odometry': {'mode': 'odom'}}, 'robot.odometry.mode'),
    ],
)
def test_a_wrong_value_is_a_problem(tmp_path, change, problem):
    folder = measured(tmp_path)
    robot = robot_block(folder)
    robot.update(change)
    write_robot(folder, robot)
    problems, _ = structural(folder)
    assert len(problems) == 1 and problem in problems[0], problems


@pytest.mark.parametrize('namespace', [None, '', '/', 'm20/', '/m20', 'fleet/m20'])
def test_a_namespace_may_be_empty_or_carry_slashes(tmp_path, namespace):
    folder = measured(tmp_path)
    robot = robot_block(folder)
    robot['driver'] = {'namespace': namespace}  # no cmd_vel_topic: the default
    write_robot(folder, robot)
    assert structural(folder) == ([], [])


def test_no_lidar_is_pending(tmp_path):
    folder = measured(tmp_path)
    robot = robot_block(folder)
    robot['sensors'] = {'lidars': ['']}
    write_robot(folder, robot)
    assert structural(folder) == ([], ['robot.sensors.lidars'])
    del robot['sensors']
    write_robot(folder, robot)
    assert structural(folder) == ([], ['robot.sensors.lidars'])


def test_a_preset_or_an_unwatched_odometry_leaves_nothing_pending(tmp_path):
    folder = measured(tmp_path)
    robot = robot_block(folder)
    robot['odometry'] = {'method': 'fast_lio'}
    write_robot(folder, robot)
    assert structural(folder) == ([], [])
    robot['odometry'] = {'method': 'external', 'watch': False}
    write_robot(folder, robot)
    assert structural(folder) == ([], [])


def test_no_robot_block(tmp_path):
    folder = measured(tmp_path)
    (folder / 'robot.yaml').write_text('robot: {}\n')
    assert 'no robot block' in structural(folder)[0][0]


def test_the_check_of_the_built_stack_is_used_when_it_imports(tmp_path, monkeypatch):
    seen = []
    monkeypatch.setattr(
        check, 'ros_check', lambda: (lambda p: seen.append(p) or ['x'], lambda p: ['y'])
    )
    assert check.check(tmp_path) == ('dharma_bringup', ['x'], ['y'])
    assert check.check(tmp_path, structural=True)[0] == 'structural'
    assert seen == [str(tmp_path)]


def run(*args: str) -> subprocess.CompletedProcess:
    return subprocess.run(
        [sys.executable, str(SCRIPT), '--structural', *args],
        capture_output=True,
        text=True,
        check=False,
    )


def test_the_command_line(tmp_path):
    good, bad = measured(tmp_path / 'a'), example(tmp_path / 'b')
    (bad / 'bringup.yaml').write_text('a: [\n')
    done = run(str(good), str(bad))
    assert done.returncode == 1, done.stdout
    assert f'{good}: ok (structural check)' in done.stdout
    assert f'{bad}: 1 problem(s) (structural check)' in done.stdout
    assert '  pending: robot.sensors.lidar.main.topic' in done.stdout
    assert run(str(good)).returncode == 0
    assert run(str(example(tmp_path / 'c'))).returncode == 0  # pending only
    assert run('--strict', str(tmp_path / 'c' / 'example')).returncode == 1


@pytest.mark.skipif(not HUB_EXAMPLE.is_dir(), reason='no robots/example in this checkout')
def test_the_hub_example_has_no_problem():
    problems, pending = structural(HUB_EXAMPLE)
    assert problems == []
    assert {f'robot.{name}' for name in check.MEASURED} <= set(pending)
