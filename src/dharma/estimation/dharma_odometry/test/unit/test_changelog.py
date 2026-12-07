from __future__ import annotations

import ast
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
NEEDS = re.compile(r'Needs\s+dharma_utils\s+with\s+[^.]*?`ros\.launch\.(\w+)`')


def unreleased() -> str:
    text = (ROOT / 'CHANGELOG.md').read_text()
    return text.split('## [Unreleased]', 1)[1].split('\n## [', 1)[0]


def launch_calls() -> set:
    tree = ast.parse((ROOT / 'launch' / 'odometry.launch.py').read_text())
    return {
        node.func.attr
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and isinstance(node.func.value, ast.Name)
        and node.func.value.id == 'dl'
    }


def test_the_dharma_utils_the_changelog_needs_is_what_the_launch_calls():
    needed = set(NEEDS.findall(' '.join(unreleased().split())))
    assert needed, 'the [Unreleased] section names no dharma_utils requirement'
    assert needed <= launch_calls(), f'not called by the launch: {needed - launch_calls()}'


def readme_defaults() -> dict:
    rows = re.findall(r'(?m)^\| `([\w.]+)` +\| `([^`]*)` +\|', (ROOT / 'README.md').read_text())
    return dict(rows)


def test_the_defaults_the_changelog_names_are_the_readme_defaults():
    named = re.findall(r'`([\w.]+)` \(default `([^`]*)`', ' '.join(unreleased().split()))
    assert named, 'the [Unreleased] section names no default'
    table = readme_defaults()
    wrong = {name: value for name, value in named if table.get(name, value) != value}
    assert not wrong, f'the README defaults are {[table[n] for n in wrong]}: {wrong}'


def test_the_changelog_does_not_call_the_preset_unread():
    assert 'presets' in (ROOT / 'launch' / 'odometry.launch.py').read_text()
    assert 'nothing reads it' not in ' '.join(unreleased().split())
