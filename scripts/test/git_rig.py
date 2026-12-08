"""Git repositories and a PATH for the tests that run the scripts on a temporary hub."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess

IDENTITY = ('-c', 'user.name=test', '-c', 'user.email=test@example.com')


def git(cwd: Path, *args: str) -> str:
    """Run git in cwd with a test identity; return its stripped output."""
    return subprocess.run(
        ['git', *IDENTITY, *args], cwd=cwd, capture_output=True, text=True, check=True
    ).stdout.strip()


def init_repo(repo: Path) -> None:
    """Create a repository on main (git 2.25 of Focal has no init -b)."""
    git(repo, 'init', '-q')
    git(repo, 'symbolic-ref', 'HEAD', 'refs/heads/main')


def commit(repo: Path, text: str) -> str:
    """Commit text as the file 'file'; return the commit."""
    (repo / 'file').write_text(text)
    git(repo, 'add', 'file')
    git(repo, 'commit', '-q', '-m', text)
    return git(repo, 'rev-parse', 'HEAD')


def tools_without(tools: Path, name: str) -> None:
    """Fill tools with links to every program on PATH but name (e.g. vcs: a runner has none)."""
    tools.mkdir(exist_ok=True)
    for directory in os.environ['PATH'].split(os.pathsep):
        for tool in Path(directory).glob('*') if Path(directory).is_dir() else ():
            if tool.name != name and not os.path.lexists(tools / tool.name):
                (tools / tool.name).symlink_to(tool)
