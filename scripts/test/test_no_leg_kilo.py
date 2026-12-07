"""Leg-KILO is dropped (dharma_odometry #26): the hub names it only in history and literature."""

from __future__ import annotations

from pathlib import Path
import re

from _changelog import newest

ROOT = Path(__file__).resolve().parents[2]
NAME = re.compile(r'leg[ _-]?kilo', re.IGNORECASE)
# What the hub ships or documents today; the changelog, the built PDF and the paper's related
# work (a citation of the method, not a feature of the stack) keep the name.
FILES = ['external.repos', 'docs/site/index.md', 'docs/paper/sections/methods.tex']
TREES = {
    'docker': '*',
    '.github': '*.yml',
    'docs/guide': '*.md',
    'docs/diagrams': '*',
    'docs/manual/chapters': '*.tex',
    'src/robot_bringup': '*',
}


def shipped() -> list[Path]:
    found = [ROOT / name for name in FILES]
    for tree, pattern in TREES.items():
        found += [p for p in (ROOT / tree).rglob(pattern) if p.is_file()]
    return found


def test_nothing_shipped_names_leg_kilo():
    named = [
        str(p.relative_to(ROOT))
        for p in shipped()
        if NAME.search(p.read_text(encoding='utf-8', errors='ignore'))
    ]
    assert named == []


def test_the_changelog_says_leg_kilo_is_gone_from_the_hub():
    text = ' '.join((ROOT / 'CHANGELOG.md').read_text(encoding='utf-8').split())
    unreleased = newest(text, ' ## [')
    assert 'The hub no longer names Leg-KILO' in unreleased
