"""The repository's own files: what git tracks, never worktrees or build output under it."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess

# Without git (an exported tree): skip what a checkout keeps out of git.
SKIP = ('.git', '.wt', 'build', 'install', 'log', 'node_modules', '__pycache__')


def skipped(name: str) -> bool:
    """Return whether a folder is local output: a worktree, a build, install or log folder."""
    return any(name == s or name.startswith(f'{s}-') for s in SKIP) or name.endswith('_cache')


def repo_files(root: Path) -> list[Path]:
    """Return the files of the checkout at root that git tracks (and that exist), sorted."""
    try:
        out = subprocess.run(
            ['git', '-C', str(root), 'ls-files', '-z'],
            capture_output=True,
            check=True,
            text=True,
        ).stdout
    except (OSError, subprocess.CalledProcessError):
        return walked(root)
    found = (root / name for name in out.split('\0') if name)
    return sorted(p for p in found if p.is_file() or p.is_symlink())


def walked(root: Path) -> list[Path]:
    """Return the files under root, local output folders skipped (no git)."""
    out = []
    for directory, dirs, names in os.walk(root):
        dirs[:] = [d for d in dirs if not skipped(d)]
        out += [Path(directory, n) for n in names]
    return sorted(out)
