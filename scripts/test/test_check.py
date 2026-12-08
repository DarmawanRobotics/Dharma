"""scripts/check.sh and scripts/changed_packages.py: which packages a change touches."""

from __future__ import annotations

import importlib.util
import os
from pathlib import Path
import shutil
import stat
import subprocess
import sys

from git_rig import git, init_repo
import pytest

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location(
    'changed_packages', ROOT / 'scripts' / 'changed_packages.py'
)
cp = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = cp
SPEC.loader.exec_module(cp)

MANIFEST = '<?xml version="1.0"?>\n<package format="3">\n  <name>{}</name>\n</package>\n'
LOG = '#!/usr/bin/env bash\nprintf "%s\\n" "$*" >> "$FAKE/{}.log"\n'


def package(root: Path, folder: str, name: str) -> None:
    (root / folder).mkdir(parents=True, exist_ok=True)
    (root / folder / 'package.xml').write_text(MANIFEST.format(name))


@pytest.fixture
def tree(tmp_path):
    """A hub with a plain, two grouped, a renamed, an ignored and a third-party package."""
    package(tmp_path, 'src/dharma/core/dharma_utils', 'dharma_utils')
    package(tmp_path, 'src/drivers/arm_driver', 'arm_driver')  # a folder that holds two
    package(tmp_path, 'src/drivers/base_driver', 'base_driver')
    package(tmp_path, 'src/dharma/system/bringup', 'dharma_bringup')  # the folder is not the name
    package(tmp_path, 'src/ignored', 'ignored')
    (tmp_path / 'src/ignored/COLCON_IGNORE').write_text('')
    package(tmp_path, 'src/external/fast_lio', 'fast_lio')
    package(tmp_path, 'build/dharma_utils', 'stale')  # outside src/
    return tmp_path


def touched(tree: Path, *paths: str) -> list:
    return cp.changed_packages(paths, cp.find_packages(tree))


def test_finds_every_package_under_src(tree):
    assert sorted(cp.find_packages(tree).values()) == [
        'arm_driver', 'base_driver', 'dharma_bringup', 'dharma_utils', 'fast_lio',
    ]  # fmt: skip


def test_a_file_belongs_to_its_package(tree):
    assert touched(tree, 'src/dharma/core/dharma_utils/dharma_utils/io.py') == ['dharma_utils']
    assert touched(tree, 'src/dharma/core/dharma_utils/package.xml') == ['dharma_utils']
    assert touched(tree, 'src/dharma/system/bringup/launch/robot.launch.py') == ['dharma_bringup']


def test_grouped_packages_are_told_apart(tree):
    assert touched(tree, 'src/drivers/arm_driver/arm_driver/node.py') == ['arm_driver']
    assert touched(tree, 'src/drivers/base_driver/test/test_style.py') == ['base_driver']
    # the folder that holds both is no package: its README builds nothing
    assert touched(tree, 'src/drivers/README.md') == []


def test_paths_outside_packages_touch_none(tree):
    assert touched(tree, 'README.md', 'scripts/check.sh', 'docs/guide/README.md', '') == []
    assert touched(tree, 'src/ignored/x.py') == []


def test_the_example_robot_folder_touches_the_bringup(tree):
    assert touched(tree, 'robots/example/robot.yaml') == ['dharma_bringup']


def test_the_example_robot_folder_touches_nothing_without_the_bringup(tree):
    packages = {k: v for k, v in cp.find_packages(tree).items() if v != 'dharma_bringup'}
    assert cp.changed_packages(['robots/example/robot.yaml'], packages) == []


def test_ruff_config_touches_every_package_but_third_party(tree):
    assert touched(tree, 'ruff.toml') == [
        'arm_driver', 'base_driver', 'dharma_bringup', 'dharma_utils',
    ]  # fmt: skip


def test_deleted_paths_still_count(tree):
    assert touched(tree, 'src/dharma/core/dharma_utils/dharma_utils/gone.py') == ['dharma_utils']


def test_the_hub_maps_its_own_layout():
    packages = cp.find_packages(ROOT)
    assert packages['src/dharma/navigation/dharma_control'] == 'dharma_control'
    assert packages['src/dharma/system/dharma_bringup'] == 'dharma_bringup'
    assert sum(folder.startswith('src/dharma/') for folder in packages) == 14


def test_command_line_reads_stdin(tree):
    run = subprocess.run(
        [sys.executable, str(ROOT / 'scripts' / 'changed_packages.py'), '--root', str(tree)],
        input='robots/example/stack.yaml\nsrc/dharma/core/dharma_utils/setup.py\nREADME.md\n',
        capture_output=True, text=True, check=True,
    )  # fmt: skip
    assert run.stdout.splitlines() == ['dharma_bringup', 'dharma_utils']


def stub(bin_dir: Path, name: str) -> None:
    path = bin_dir / name
    path.write_text(LOG.format(name))
    path.chmod(path.stat().st_mode | stat.S_IEXEC)


@pytest.fixture
def repo(tree):
    """The tree as a git repository on main, then a branch; pre-commit and docker are stubs."""
    (tree / 'scripts').mkdir()
    for script in ('check.sh', 'dev.sh', 'changed_packages.py'):
        shutil.copy(ROOT / 'scripts' / script, tree / 'scripts' / script)
    (tree / '.gitignore').write_text('/bin/\n/build/\n*.log\n')
    init_repo(tree)
    git(tree, 'add', '-A')
    git(tree, 'commit', '-q', '-m', 'base')
    git(tree, 'checkout', '-q', '-b', 'topic')
    (tree / 'bin').mkdir()
    stub(tree / 'bin', 'pre-commit')
    stub(tree / 'bin', 'docker')
    return tree


def check(repo: Path, *args: str) -> subprocess.CompletedProcess:
    env = {**os.environ, 'PATH': f'{repo / "bin"}:{os.environ["PATH"]}', 'FAKE': str(repo)}
    env.pop('ROS_DOMAIN_ID', None)
    env.pop('DHARMA_DISTRO', None)
    return subprocess.run(
        ['bash', str(repo / 'scripts' / 'check.sh'), *args],
        capture_output=True, text=True, env=env, check=False,
    )  # fmt: skip


def log(repo: Path, name: str) -> list:
    path = repo / f'{name}.log'
    return path.read_text().splitlines() if path.exists() else []


def test_check_lints_and_builds_what_changed(repo):
    (repo / 'src/dharma/core/dharma_utils/new.py').write_text('')  # untracked
    (repo / 'src/dharma/system/bringup/package.xml').write_text(
        MANIFEST.format('dharma_bringup') + '\n'
    )
    run = check(repo, '--domain-id', '34', '--distro', 'jazzy')
    assert run.returncode == 0, run.stdout + run.stderr
    assert log(repo, 'pre-commit') == [
        'run --files src/dharma/core/dharma_utils/new.py src/dharma/system/bringup/package.xml'
    ]
    docker = log(repo, 'docker')
    assert all('-e ROS_DOMAIN_ID=34' in line for line in docker)
    assert all('dev-jazzy' in line for line in docker)
    colcon = [line.split('&& ')[-1] for line in docker]
    assert (
        colcon[0] == 'colcon build --packages-above-and-dependencies dharma_bringup dharma_utils'
    )
    assert colcon[2].endswith('--packages-above dharma_bringup dharma_utils')
    assert colcon[2].startswith('colcon test --base-paths')


def test_check_without_package_changes_builds_nothing(repo):
    (repo / 'README.md').write_text('# hub\n')
    run = check(repo)
    assert run.returncode == 0, run.stdout + run.stderr
    assert log(repo, 'pre-commit') == ['run --files README.md']
    assert log(repo, 'docker') == []
    assert 'no package changed' in run.stdout


def test_check_all_runs_every_file_and_package(repo):
    run = check(repo, '--all', '--no-build')
    assert run.returncode == 0, run.stdout + run.stderr
    assert log(repo, 'pre-commit') == ['run --all-files']
    assert log(repo, 'docker') == []


def test_check_fails_when_a_step_fails(repo):
    (repo / 'bin' / 'pre-commit').write_text('#!/usr/bin/env bash\nexit 1\n')
    (repo / 'README.md').write_text('# hub\n')
    run = check(repo, '--no-build')
    assert run.returncode == 1
    assert 'check failed: pre-commit' in run.stderr


def test_check_refuses_an_unknown_base(repo):
    run = check(repo, '--base', 'no-such-ref')
    assert run.returncode == 1
    assert "unknown base ref 'no-such-ref'" in run.stderr


def test_dev_runs_a_linked_worktree_in_its_folder_of_the_mount(repo):
    git(repo, 'worktree', 'add', '-q', '.wt/topic2', '-b', 'topic2')
    env = {**os.environ, 'PATH': f'{repo / "bin"}:{os.environ["PATH"]}', 'FAKE': str(repo)}
    for script in (repo / 'scripts' / 'dev.sh', repo / '.wt/topic2/scripts/dev.sh'):
        subprocess.run(['bash', str(script), 'exec', 'true'], env=env, check=True)
    hub, worktree = log(repo, 'docker')
    assert 'cd "$WS" &&' in hub
    assert 'cd "$WS/.wt/topic2" &&' in worktree
