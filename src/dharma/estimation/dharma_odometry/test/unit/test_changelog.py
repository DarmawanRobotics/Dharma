from __future__ import annotations

import ast
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
NEEDS = re.compile(r'Needs\s+dharma_utils\s+with\s+[^.]*?`ros\.launch\.(\w+)`')


def unreleased() -> str:
    """The newest entries: [Unreleased], or the latest release when [Unreleased] is empty."""
    text = (ROOT / 'CHANGELOG.md').read_text()
    sections = text.split('## [Unreleased]', 1)[1].split('\n## [')
    newest = sections[0]
    if not newest.strip() and len(sections) > 1:
        newest = sections[1].split('\n', 1)[1]
    return newest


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


LEG_KILO = re.compile(r'leg[-_ ]?kilo', re.IGNORECASE)
# files a user reads or the build uses; the CHANGELOG keeps the history, the launch names it
# only to refuse it (test_launch.py)
SHIPPED = ('README.md', 'docs', 'config', 'package.xml', 'setup.py', '.github')


def test_nothing_shipped_names_leg_kilo():
    files = [ROOT / name for name in SHIPPED]
    files = [f for top in files for f in ([top] if top.is_file() else top.rglob('*'))]
    files = [f for f in files if '__pycache__' not in f.parts]
    named = [
        str(f.relative_to(ROOT))
        for f in files
        if f.is_file() and LEG_KILO.search(f.read_text(errors='replace'))
    ]
    assert not named, f'Leg-KILO is dropped but named in {named}'


def test_the_breaking_entry_says_how_to_move_off_leg_kilo():
    text = ' '.join(unreleased().split())
    assert 'BREAKING CHANGE' in text
    entry = text.split('`method:=leg_kilo`', 1)
    assert len(entry) == 2, 'no [Unreleased] entry names method:=leg_kilo'
    assert 'method:=external' in entry[1][:600], 'the entry gives no migration'
