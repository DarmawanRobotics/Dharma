#!/usr/bin/env python3
"""Fail when a committed docs export is older than its sources (diagrams, manual, paper)."""

# python3 scripts/docs_fresh.py [--repo DIR]
#
# The draw.io exports (docs/diagrams/pdf, docs/diagrams/svg) and the PDFs (docs/pdf) are built
# on a laptop and committed. An export is fresh when the last commit that changed it contains
# the last commit that changed any of its sources (the same commit or a later one on top of it).
# Comparing bytes does not work: draw.io and LaTeX write dates and IDs into every PDF, and other
# draw.io versions write other SVG. Needs the whole history (actions/checkout fetch-depth: 0).

from __future__ import annotations

import argparse
from pathlib import Path
import subprocess
import sys

DOCS = 'docs'
# sources of the two documents besides the diagram exports; manual/tools only generates
MANUAL = ['docs/manual', ':(exclude)docs/manual/tools', 'docs/paper/references.bib']
PAPER = ['docs/paper']
COMMON = ['docs/authors.tex', 'docs/macros.tex', 'docs/diagrams/pdf']


def git(repo: Path, *args: str) -> subprocess.CompletedProcess:
    """Run git in repo; output as text."""
    return subprocess.run(['git', *args], cwd=repo, capture_output=True, text=True, check=False)


def last_commit(repo: Path, paths) -> str:
    """Return the last commit that changed any of paths ('' if none)."""
    out = git(repo, 'log', '-1', '--format=%H', '--', *paths)
    if out.returncode != 0:
        raise SystemExit(f'docs_fresh: git log failed: {out.stderr.strip()}')
    return out.stdout.strip()


def contains(repo: Path, newer: str, older: str) -> bool:
    """Return True when commit older is newer or one of its ancestors."""
    return git(repo, 'merge-base', '--is-ancestor', older, newer).returncode == 0


def rules(repo: Path) -> list:
    """Return (export, sources) for every committed export."""
    out = []
    for source in sorted((repo / DOCS / 'diagrams').glob('*.drawio')):
        rel = source.relative_to(repo).as_posix()
        for kind in ('pdf', 'svg'):
            out.append((f'{DOCS}/diagrams/{kind}/{source.stem}.{kind}', [rel]))
    for document, sources in (('manual', MANUAL), ('paper', PAPER)):
        if (repo / DOCS / document).is_dir():  # a product made from the template has neither
            out.append((f'{DOCS}/pdf/dharma_{document}.pdf', sources + COMMON))
    return out


def stale(repo: Path) -> list:
    """Return messages for every export that is missing or older than its sources."""
    problems = []
    for export, sources in rules(repo):
        made = last_commit(repo, [export])
        if not made:
            problems.append(f'{export}: not committed (sources: {", ".join(sources)})')
            continue
        changed = last_commit(repo, sources)
        if changed and not contains(repo, made, changed):
            subject = git(repo, 'log', '-1', '--format=%h %s', changed).stdout.strip()
            problems.append(f'{export}: older than its sources, last changed in {subject}')
    return problems


def main() -> int:
    """Check the repository and print what to rebuild."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo', type=Path, default=Path(__file__).resolve().parents[1])
    args = parser.parse_args()
    if git(args.repo, 'rev-parse', '--is-shallow-repository').stdout.strip() == 'true':
        print('docs_fresh: shallow clone, the history is needed (fetch-depth: 0)', file=sys.stderr)
        return 2
    problems = stale(args.repo)
    for line in problems:
        print(line)
    if problems:
        print(
            'Rebuild and commit them: make -C docs diagrams (draw.io, or DRAWIO_DOCKER=1), '
            'then make -C docs pdf'
        )
        return 1
    print('docs exports are up to date with their sources')
    return 0


if __name__ == '__main__':
    sys.exit(main())
