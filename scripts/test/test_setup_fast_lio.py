"""scripts/setup.sh install fast_lio: FAST_LIO of external.repos alone (fake vcs)."""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import subprocess

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = ('setup.sh', 'provision.sh')
# Records the .repos file it reads and checks out every repository of it (an empty .git).
VCS = """#!/usr/bin/env bash
cat > "$FAKE/import.repos"
for checkout in $(sed -nE 's/^  ([A-Za-z0-9_./-]+):[[:space:]]*$/\\1/p' "$FAKE/import.repos"); do
    mkdir -p "${@: -1}/$checkout/.git"
done
"""


@pytest.fixture
def hub(tmp_path):
    """A hub with the scripts and the real external.repos, a fake vcs on PATH."""
    hub = tmp_path / 'hub'
    (hub / 'scripts').mkdir(parents=True)
    for name in SCRIPTS:
        shutil.copy(ROOT / 'scripts' / name, hub / 'scripts' / name)
    shutil.copy(ROOT / 'external.repos', hub / 'external.repos')
    (tmp_path / 'bin').mkdir()
    vcs = tmp_path / 'bin' / 'vcs'
    vcs.write_text(VCS)
    vcs.chmod(0o755)
    return hub


def run_setup(hub: Path, *args: str) -> subprocess.CompletedProcess:
    env = {
        **os.environ,
        'FAKE': str(hub.parent),
        'PATH': f'{hub.parent / "bin"}:{os.environ["PATH"]}',
    }
    return subprocess.run(
        ['bash', str(hub / 'scripts' / 'setup.sh'), *args],
        capture_output=True,
        text=True,
        env=env,
        check=False,
    )


def imported(hub: Path) -> dict:
    """Return the repositories the fake vcs was given."""
    return yaml.safe_load((hub.parent / 'import.repos').read_text())['repositories']


def test_fast_lio_imports_fast_lio_alone_as_listed(hub):
    done = run_setup(hub, 'install', 'fast_lio')
    assert done.returncode == 0, done.stdout + done.stderr
    listed = yaml.safe_load((ROOT / 'external.repos').read_text())['repositories']
    assert imported(hub) == {'external/FAST_LIO': listed['external/FAST_LIO']}
    assert not (hub / 'src' / 'external' / 'livox_ros_driver2').exists()


def test_fast_lio_alone_is_ok_while_external_still_misses_the_livox_driver(hub):
    run_setup(hub, 'install', 'fast_lio')
    fast_lio = run_setup(hub, 'check', 'fast_lio').stdout
    external = run_setup(hub, 'check', 'external').stdout
    assert ' ok ' in fast_lio and 'src/external/FAST_LIO' in fast_lio
    assert ' ok ' not in external and 'external/livox_ros_driver2' in external


def test_external_still_imports_every_repository(hub):
    done = run_setup(hub, 'install', 'external')
    assert done.returncode == 0, done.stdout + done.stderr
    assert set(imported(hub)) == {'external/livox_ros_driver2', 'external/FAST_LIO'}
