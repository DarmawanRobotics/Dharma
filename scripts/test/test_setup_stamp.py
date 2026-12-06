"""scripts/setup.sh: check asks for a rebuild after any checkout moved (fake colcon)."""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = ('setup.sh', 'provision.sh')
STACK = 'src/dharma/core/dharma_a'
EXTERNAL = 'src/external/vendor_b'
COLCON = '#!/usr/bin/env bash\nmkdir -p install/pkg && touch install/setup.bash\n'


def git(cwd: Path, *args: str) -> None:
    identity = ['-c', 'user.name=test', '-c', 'user.email=test@example.com']
    subprocess.run(['git', *identity, *args], cwd=cwd, capture_output=True, check=True)


def commit(repo: Path, text: str) -> None:
    (repo / 'file').write_text(text)
    git(repo, 'add', 'file')
    git(repo, 'commit', '-q', '-m', text)


@pytest.fixture
def hub(tmp_path):
    """A hub with one stack and one external checkout, all committed, a fake colcon and ROS."""
    hub = tmp_path / 'hub'
    (hub / 'scripts').mkdir(parents=True)
    for name in SCRIPTS:
        if (ROOT / 'scripts' / name).is_file():
            shutil.copy(ROOT / 'scripts' / name, hub / 'scripts' / name)
    entry = 'repositories:\n  {}:\n    type: git\n    url: x\n    version: main\n'
    (hub / 'dharma.repos').write_text(entry.format(STACK[len('src/') :]))
    (hub / 'external.repos').write_text(entry.format(EXTERNAL[len('src/') :]))
    for repo in (hub, hub / STACK, hub / EXTERNAL):
        repo.mkdir(parents=True, exist_ok=True)
        git(repo, 'init', '-q')
        commit(repo, 'first')
    (tmp_path / 'bin').mkdir()
    colcon = tmp_path / 'bin' / 'colcon'
    colcon.write_text(COLCON)
    colcon.chmod(0o755)
    (tmp_path / 'ros').mkdir()
    (tmp_path / 'ros' / 'setup.bash').write_text('')  # CI runs without ROS
    return hub


def run_setup(hub: Path, *args: str) -> str:
    env = {
        **os.environ,
        'FORCE': '1',
        'PATH': f'{hub.parent / "bin"}:{os.environ["PATH"]}',
        'ROS_SETUP': str(hub.parent / 'ros' / 'setup.bash'),
    }
    result = subprocess.run(
        ['bash', str(hub / 'scripts' / 'setup.sh'), *args],
        capture_output=True,
        text=True,
        env=env,
        check=False,
    )
    return result.stdout + result.stderr


def build_line(hub: Path) -> str:
    lines = [line for line in run_setup(hub, 'check', 'build').splitlines() if ' build ' in line]
    assert len(lines) == 1, lines
    return lines[0]


def test_build_is_ok_right_after_the_build(hub):
    run_setup(hub, 'install', 'build')
    assert ' ok ' in build_line(hub)


@pytest.mark.parametrize('moved', [STACK, EXTERNAL, '.'])
def test_check_asks_for_a_rebuild_after_any_checkout_moves(hub, moved):
    run_setup(hub, 'install', 'build')
    commit(hub / moved, 'second')
    line = build_line(hub)
    assert 'rebuild' in line and ' ok ' not in line
    assert (moved if moved != '.' else 'hub') in line
