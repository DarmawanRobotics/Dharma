"""scripts/new_robot.py: a robot config folder copied from the example, the namespace set."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import subprocess
import sys

import pytest
from robot_folder import EXAMPLE_ROBOT, example, robot_block

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / 'scripts' / 'new_robot.py'
SPEC = importlib.util.spec_from_file_location('new_robot', SCRIPT)
new = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = new
SPEC.loader.exec_module(new)
HUB_EXAMPLE = ROOT / 'robots' / 'example'


def test_validate():
    assert new.validate('m20_unit3', 'm20') == []
    assert len(new.validate('../x', '1x')) == 2
    assert new.validate('m20', 'm20/base')  # one segment
    assert new.validate('.hidden', 'm20')


def test_the_namespace_line_is_replaced_with_its_comment_kept():
    text = EXAMPLE_ROBOT.replace('namespace: robot', 'namespace: robot # the driver')
    out = new.set_namespace(text, 'lite3')
    assert new.driver_namespace(out) == 'lite3'
    assert '      namespace: lite3 # the driver\n' in out
    assert out.replace('lite3', 'robot') == text  # nothing else changed


def test_a_file_without_one_driver_namespace_line_is_refused():
    with pytest.raises(new.RobotError, match='0 namespace lines'):
        new.set_namespace('/**:\n  ros__parameters: {}\n', 'm20')
    twice = EXAMPLE_ROBOT + '      other:\n        namespace: x\n'
    with pytest.raises(new.RobotError, match='2 namespace lines'):
        new.set_namespace(twice, 'm20')


def test_writes_the_folder(tmp_path):
    source = example(tmp_path / 'hub')
    target = new.new_robot('m20_unit3', 'm20', tmp_path / 'robots', source)
    assert target == tmp_path / 'robots' / 'm20_unit3'
    names = sorted(p.relative_to(target).as_posix() for p in target.rglob('*'))
    assert names == [
        'bringup.yaml', 'robot.yaml', 'sim.yaml', 'sites', 'sites/.gitkeep', 'stack.yaml',
    ]  # fmt: skip
    assert robot_block(target)['driver']['namespace'] == 'm20'
    assert (target / 'bringup.yaml').read_text() == (source / 'bringup.yaml').read_text()
    assert robot_block(source)['driver']['namespace'] == 'robot'  # the example is untouched


def test_an_example_without_sites_gives_an_empty_sites_folder(tmp_path):
    source = example(tmp_path / 'hub')
    (source / 'sites' / '.gitkeep').unlink()
    (source / 'sites').rmdir()
    target = new.new_robot('m20', 'm20', tmp_path / 'robots', source)
    assert sorted(p.name for p in (target / 'sites').iterdir()) == ['.gitkeep']


def test_an_existing_folder_and_a_missing_example_are_refused(tmp_path):
    source = example(tmp_path / 'hub')
    new.new_robot('m20', 'm20', tmp_path, source)
    with pytest.raises(new.RobotError, match='exists already'):
        new.new_robot('m20', 'm20', tmp_path, source)
    with pytest.raises(new.RobotError, match=r'no robot\.yaml'):
        new.new_robot('lite3', 'lite3', tmp_path, tmp_path / 'nowhere')
    with pytest.raises(new.RobotError, match='--namespace'):
        new.new_robot('lite3', 'lite-3', tmp_path, source)
    assert not (tmp_path / 'lite3').exists()


def test_the_command_line(tmp_path):
    source = example(tmp_path / 'hub')
    args = [sys.executable, str(SCRIPT), 'm20', '--namespace', 'm20', '--out', str(tmp_path)]
    run = subprocess.run(
        [*args, '--example', str(source)], capture_output=True, text=True, check=False
    )
    assert run.returncode == 0, run.stderr
    assert 'check_robot.py' in run.stdout
    assert robot_block(tmp_path / 'm20')['driver']['namespace'] == 'm20'
    again = subprocess.run(
        [*args, '--example', str(source)], capture_output=True, text=True, check=False
    )
    assert again.returncode == 2 and 'exists already' in again.stderr


@pytest.mark.skipif(not HUB_EXAMPLE.is_dir(), reason='no robots/example in this checkout')
def test_the_hub_example_takes_a_namespace(tmp_path):
    target = new.new_robot('m20', 'm20', tmp_path)
    assert robot_block(target)['driver']['namespace'] == 'm20'
    for name in ('robot.yaml', 'bringup.yaml', 'stack.yaml', 'sim.yaml', 'sites/.gitkeep'):
        assert (target / name).is_file(), name
