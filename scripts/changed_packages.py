#!/usr/bin/env python3
"""Print the colcon packages that a set of changed paths touches (scripts/check.sh uses it)."""

# scripts/changed_packages.py [--root DIR] [path ...]   (no path: one path per line on stdin)
# A path belongs to the package whose folder (the one with package.xml) holds it, the nearest
# one when a package folder holds another. A change of a file that every package reads
# (ruff.toml: the style tests check against it) touches every package; a change of the example
# robot config folder (robots/) touches dharma_bringup, whose tests read it. Other paths (docs,
# scripts, the hub CHANGELOG) touch none. Python 3.8, no ROS.

from __future__ import annotations

import argparse
import os
from pathlib import Path
import re
import sys

NAME_RE = re.compile(r'<name>\s*([^<\s]+)\s*</name>')
SKIP_DIRS = {'.git', 'build', 'install', 'log', '__pycache__', 'node_modules'}
IGNORE_MARKERS = ('COLCON_IGNORE', 'AMENT_IGNORE')
EVERY_PACKAGE = ('ruff.toml',)  # read by the style tests of every package
FOLDER_PACKAGES = {'robots/': 'dharma_bringup'}  # its tests read robots/example


def find_packages(root: Path) -> dict:
    """Return {folder relative to root (posix): package name} for every package under src/."""
    packages = {}
    src = root / 'src'
    for directory, dirs, files in os.walk(str(src)):
        dirs[:] = sorted(d for d in dirs if d not in SKIP_DIRS and not d.startswith('.'))
        if any(marker in files for marker in IGNORE_MARKERS):
            dirs[:] = []
            continue
        if 'package.xml' in files:
            folder = Path(directory)
            match = NAME_RE.search((folder / 'package.xml').read_text())
            name = match.group(1) if match else folder.name
            packages[folder.relative_to(root).as_posix()] = name
    return packages


def owner(path: str, packages: dict) -> str | None:
    """Return the package whose folder holds path (the nearest one), None for none."""
    parts = Path(path).as_posix().strip('/').split('/')
    for end in range(len(parts) - 1, 0, -1):
        name = packages.get('/'.join(parts[:end]))
        if name:
            return name
    return None


def changed_packages(paths, packages: dict) -> list:
    """Return the sorted names of the packages that the changed paths touch."""
    names = set()
    for line in paths:
        path = line.strip()
        if not path:
            continue
        if path in EVERY_PACKAGE:
            names.update(
                name for folder, name in packages.items() if not folder.startswith('src/external/')
            )
            continue
        name = owner(path, packages) or next(
            (n for prefix, n in FOLDER_PACKAGES.items() if path.startswith(prefix)), None
        )
        if name in packages.values():
            names.add(name)
    return sorted(names)


def main(argv=None) -> int:
    """Print one package name per line."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument('paths', nargs='*', help='changed paths relative to the root')
    args = parser.parse_args(argv)
    paths = args.paths or sys.stdin.read().splitlines()
    for name in changed_packages(paths, find_packages(args.root)):
        sys.stdout.write(name + '\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
