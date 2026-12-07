#!/usr/bin/env python3
"""Set a new Dharma version everywhere it is written (the stack packages, CHANGELOGs, docs)."""

# scripts/release.py X.Y.Z [--date YYYY-MM-DD] [--dry-run] [--allow-empty NAME ...]
# One version for the whole stack: <version> of every package.xml in src/dharma, version= of
# their setup.py, __version__ of their modules, `## [Unreleased]` of the hub CHANGELOG and of
# every package CHANGELOG moved to `## [X.Y.Z] - date` under a new empty [Unreleased], and the
# version in the docs. Refuses a version that is not greater than the current one and a
# CHANGELOG with nothing under [Unreleased] (--allow-empty NAME: the folder name of its package,
# `hub` for the root one). Commits and tags nothing: prints the git commands. Python 3.8.

from __future__ import annotations

import argparse
import datetime
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
STACK = 'src/dharma'
VERSION_RE = re.compile(r'^(\d+)\.(\d+)\.(\d+)$')
DATE_RE = re.compile(r'^\d{4}-\d{2}-\d{2}$')
SEMVER = r'\d+\.\d+\.\d+'
UNRELEASED = '## [Unreleased]'
EMPTY_NOTE = 'No change in this package; released with the rest of the stack.'
SKIP_DIRS = {'build', 'install', 'log', '__pycache__', 'test', 'launch', 'config'}

# (file, pattern): the version is group 2, between groups 1 and 3
PACKAGE_PATTERNS = (
    ('package.xml', r'(<version>)(' + SEMVER + r')(</version>)'),
    ('setup.py', r"(\bversion=')(" + SEMVER + r")(')"),
)
INIT_PATTERN = r"(^__version__ = ')(" + SEMVER + r")(')"
DOC_PATTERNS = (
    ('docs/authors.tex', r'(\\newcommand\{\\DharmaVersion\}\{)(' + SEMVER + r')(\})'),
    ('docs/guide/README.md', r'(all at version )(' + SEMVER + r')(\.)'),
    ('docs/guide/Topics-and-Services.md', r'(\(dharma_interfaces )(' + SEMVER + r')(\))'),
    ('docs/manual/chapters/interfaces.tex', r'(\\pkg\{dharma_interfaces\} )(' + SEMVER + r')()'),
    ('docs/diagrams/repos.drawio', r'(\(release )(' + SEMVER + r')(\))'),
    ('docs/diagrams/svg/repos.svg', r'(\(release )(' + SEMVER + r')(\))'),
)


class ReleaseError(Exception):
    """A release that must not be written."""


def parse_version(text: str) -> tuple:
    """Return (major, minor, patch) of X.Y.Z, ReleaseError otherwise."""
    match = VERSION_RE.match(text)
    if not match:
        raise ReleaseError(f'not a version X.Y.Z: {text!r}')
    return tuple(int(part) for part in match.groups())


def package_dirs(root: Path) -> list:
    """Return the folders of the stack packages (those with a package.xml), sorted."""
    return sorted(path.parent for path in (root / STACK).rglob('package.xml'))


def init_files(package: Path) -> list:
    """Return the __init__.py files of a package's Python modules that hold __version__."""
    return sorted(
        path
        for path in package.glob('*/__init__.py')
        if path.parent.name not in SKIP_DIRS and '__version__' in path.read_text()
    )


def version_files(root: Path) -> list:
    """Return (path, pattern, required) for every file that holds the stack version."""
    found = []
    for package in package_dirs(root):
        for name, pattern in PACKAGE_PATTERNS:
            if (package / name).exists():
                found.append((package / name, pattern, True))
        found.extend((path, INIT_PATTERN, True) for path in init_files(package))
    found.extend((root / name, pattern, False) for name, pattern in DOC_PATTERNS)
    return found


def changelogs(root: Path) -> list:
    """Return (name, path) of the hub CHANGELOG and of every CHANGELOG in the stack."""
    found = [('hub', root / 'CHANGELOG.md')] if (root / 'CHANGELOG.md').exists() else []
    found.extend(
        (path.parent.name, path)
        for path in sorted((root / STACK).rglob('CHANGELOG.md'))
        if not SKIP_DIRS.intersection(path.relative_to(root).parts)
    )
    return found


def current_versions(root: Path) -> dict:
    """Return {path relative to root: version} of every package.xml in the stack."""
    versions = {}
    for package in package_dirs(root):
        match = re.search(PACKAGE_PATTERNS[0][1], (package / 'package.xml').read_text())
        if match:
            versions[(package / 'package.xml').relative_to(root).as_posix()] = match.group(2)
    return versions


def release_changelog(text: str, version: str, date: str, allow_empty: bool) -> str:
    """Return the CHANGELOG with [Unreleased] released as version, an empty one on top."""
    if UNRELEASED not in text:
        raise ReleaseError(f'no "{UNRELEASED}" heading')
    head, rest = text.split(UNRELEASED, 1)
    body, sep, tail = rest.partition('\n## [')
    entries = body.strip()
    if not entries:
        if not allow_empty:
            raise ReleaseError('nothing under [Unreleased]')
        entries = EMPTY_NOTE
    released = f'{UNRELEASED}\n\n## [{version}] - {date}\n\n{entries}\n'
    return head + released + (f'\n## [{tail}' if sep else '')


def set_version(text: str, pattern: str, version: str) -> tuple:
    """Return (new text, the old versions) with every match of pattern set to version."""
    regex = re.compile(pattern, re.MULTILINE)
    old = [match.group(2) for match in regex.finditer(text)]
    return regex.sub(lambda m: m.group(1) + version + m.group(3), text), old


def plan(root: Path, version: str, date: str, allow_empty=()) -> list:
    """Return (path, new text, description) of every file the release changes."""
    new = parse_version(version)
    current = current_versions(root)
    if not current:
        raise ReleaseError(f'no package.xml under {STACK}')
    newest = max(current.values(), key=parse_version)
    if new <= parse_version(newest):
        raise ReleaseError(f'{version} is not greater than the current version {newest}')
    names = {name for name, _ in changelogs(root)}
    unknown = sorted(set(allow_empty) - names)
    if unknown:
        raise ReleaseError(f'--allow-empty: no CHANGELOG named {", ".join(unknown)}')
    changes, problems = [], []
    for name, path in changelogs(root):
        try:
            text = release_changelog(path.read_text(), version, date, name in allow_empty)
        except ReleaseError as error:
            problems.append(f'{path.relative_to(root)}: {error} (--allow-empty {name})')
            continue
        changes.append((path, text, f'[Unreleased] -> [{version}] - {date}'))
    if problems:
        raise ReleaseError('\n'.join(problems))
    for path, pattern, required in version_files(root):
        if not path.exists():
            continue
        text, old = set_version(path.read_text(), pattern, version)
        if not old:
            if required:
                raise ReleaseError(f'{path.relative_to(root)}: no version found')
            sys.stderr.write(f'warning: {path.relative_to(root)}: no version found, skipped\n')
            continue
        changes.append((path, text, f'{", ".join(sorted(set(old)))} -> {version}'))
    return changes


def main(argv=None, root: Path = ROOT) -> int:
    """Write (or with --dry-run only print) the release, then print the git commands."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('version', help='the new version, X.Y.Z')
    parser.add_argument('--date', default=datetime.date.today().isoformat(), help='YYYY-MM-DD')
    parser.add_argument('--dry-run', action='store_true', help='print, write nothing')
    parser.add_argument(
        '--allow-empty', nargs='+', default=[], metavar='NAME',
        help='release these CHANGELOGs with nothing under [Unreleased] (package folder, hub)',
    )  # fmt: skip
    args = parser.parse_args(argv)
    try:
        if not DATE_RE.match(args.date):
            raise ValueError(args.date)
        datetime.date.fromisoformat(args.date)
        changes = plan(root, args.version, args.date, args.allow_empty)
    except ValueError:
        sys.stderr.write(f'not a date YYYY-MM-DD: {args.date!r}\n')
        return 1
    except ReleaseError as error:
        sys.stderr.write(f'release {args.version} refused:\n{error}\n')
        return 1
    verb = 'would update' if args.dry_run else 'updated'
    for path, text, description in changes:
        if not args.dry_run:
            path.write_text(text)
        sys.stdout.write(f'{verb} {path.relative_to(root)}: {description}\n')
    sys.stdout.write(
        f'\n{len(changes)} files {"to change" if args.dry_run else "changed"}. Review, then:\n'
        f'  git commit -am "chore(release): {args.version}"\n'
        f'  # pull request into main; once it is merged, on main:\n'
        f'  git tag v{args.version} && git push origin v{args.version}\n'
    )
    return 0


if __name__ == '__main__':
    sys.exit(main())
