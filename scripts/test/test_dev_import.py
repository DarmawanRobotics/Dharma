"""scripts/dev.sh import without vcstool: plain git, a version is a branch, a tag or a commit."""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import subprocess

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / 'dev.sh'
REPOS = """repositories:
  external/{name}:
    type: git
    url: {url}
    version: {version}
"""


def git(cwd: Path, *args: str) -> str:
    identity = ['-c', 'user.name=test', '-c', 'user.email=test@example.com']
    return subprocess.run(
        ['git', *identity, *args], cwd=cwd, capture_output=True, text=True, check=True
    ).stdout.strip()


@pytest.fixture
def rig(tmp_path):
    """A hub with scripts/dev.sh, an upstream of two commits and a PATH without vcs."""
    upstream = tmp_path / 'upstream'
    upstream.mkdir()
    git(upstream, 'init', '-q')
    git(upstream, 'symbolic-ref', 'HEAD', 'refs/heads/main')  # Focal git: no init -b
    commits = []
    for text in ('one', 'two'):
        (upstream / 'file').write_text(text)
        git(upstream, 'add', 'file')
        git(upstream, 'commit', '-q', '-m', text)
        commits.append(git(upstream, 'rev-parse', 'HEAD'))
    git(upstream, 'tag', 'v1', commits[0])
    hub = tmp_path / 'hub'
    (hub / 'scripts').mkdir(parents=True)
    shutil.copy(SCRIPT, hub / 'scripts' / 'dev.sh')
    tools = tmp_path / 'bin'
    tools.mkdir()
    for directory in os.environ['PATH'].split(os.pathsep):
        for tool in Path(directory).glob('*') if Path(directory).is_dir() else ():
            if tool.name != 'vcs' and not os.path.lexists(tools / tool.name):
                (tools / tool.name).symlink_to(tool)
    return hub, upstream, commits, str(tools)


def run_import(rig, version: str, *args: str) -> Path:
    hub, upstream, _, path = rig
    (hub / 'external.repos').write_text(
        REPOS.format(name='pkg', url=upstream.as_uri(), version=version)
    )
    env = {**os.environ, 'PATH': path}
    subprocess.run(
        ['bash', str(hub / 'scripts' / 'dev.sh'), 'import', *args],
        capture_output=True, text=True, env=env, check=True,
    )  # fmt: skip
    return hub / 'src' / 'external' / 'pkg'


def test_import_a_branch(rig):
    assert git(run_import(rig, 'main'), 'rev-parse', 'HEAD') == rig[2][1]


def test_import_a_tag(rig):
    assert git(run_import(rig, 'v1'), 'rev-parse', 'HEAD') == rig[2][0]


def test_import_a_commit(rig):
    assert git(run_import(rig, rig[2][0]), 'rev-parse', 'HEAD') == rig[2][0]


def test_update_moves_a_checkout_to_the_listed_commit(rig):
    checkout = run_import(rig, 'main')
    assert git(run_import(rig, rig[2][0]), 'rev-parse', 'HEAD') == rig[2][1]  # kept as it is
    run_import(rig, rig[2][0], '--update')
    assert git(checkout, 'rev-parse', 'HEAD') == rig[2][0]
