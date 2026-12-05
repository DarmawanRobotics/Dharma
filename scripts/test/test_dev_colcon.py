"""scripts/dev.sh test: what the container is asked to run (docker is a stub that logs)."""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import stat
import subprocess

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / 'dev.sh'
DOCKER = '#!/usr/bin/env bash\nprintf "%s\\n" "${@: -1}" >> "$FAKE/docker.log"\n'


@pytest.fixture
def hub(tmp_path):
    """A workspace with the stack, a bringup package and third-party code."""
    for path in ('scripts', 'bin', 'src/dharma', 'src/external', 'src/my_robot_bringup'):
        (tmp_path / path).mkdir(parents=True)
    shutil.copy(SCRIPT, tmp_path / 'scripts' / 'dev.sh')
    docker = tmp_path / 'bin' / 'docker'
    docker.write_text(DOCKER)
    docker.chmod(docker.stat().st_mode | stat.S_IEXEC)
    return tmp_path


def commands(hub: Path, *args: str) -> list[str]:
    """Return the colcon commands of one dev.sh call, in order."""
    env = {**os.environ, 'PATH': f'{hub / "bin"}:{os.environ["PATH"]}', 'FAKE': str(hub)}
    subprocess.run(
        ['bash', str(hub / 'scripts' / 'dev.sh'), *args],
        capture_output=True, text=True, env=env, check=True,
    )  # fmt: skip
    log = (hub / 'docker.log').read_text().splitlines()
    return [line.split('&& ')[-1].strip() for line in log]


def test_tests_the_stack_and_the_bringup_only(hub):
    assert commands(hub, 'test') == [
        'colcon test-result --delete-yes',
        'colcon test --base-paths src/dharma src/my_robot_bringup',
        'colcon test-result --verbose',
    ]


def test_arguments_go_to_colcon_test(hub):
    run = commands(hub, 'test', '--packages-select', 'dharma_utils')
    assert run[1] == (
        'colcon test --base-paths src/dharma src/my_robot_bringup --packages-select dharma_utils'
    )


def test_base_paths_of_the_caller_replace_the_default(hub):
    run = commands(hub, 'test', '--base-paths', 'src', '--packages-select', 'fast_lio')
    assert run[1] == 'colcon test --base-paths src --packages-select fast_lio'
