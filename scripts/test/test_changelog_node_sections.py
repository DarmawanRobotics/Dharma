"""The CHANGELOG gives the right reason for the /**/<node> key of the merged parameter file."""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def node_key_entry() -> str:
    """Return the [Unreleased] entry that names the key of the merged node sections."""
    text = (ROOT / 'CHANGELOG.md').read_text(encoding='utf-8')
    unreleased = text.split('## [Unreleased]', 1)[1].split('\n## [', 1)[0]
    entries = [' '.join(e.split()) for e in unreleased.split('\n- ')]
    matches = [e for e in entries if 'the merged file keys it `/**/<node>`' in e]
    assert len(matches) == 1, 'one entry names the key of the merged node sections'
    return matches[0]


def test_the_reason_is_a_pushed_namespace_not_the_driver_namespace():
    entry = node_key_entry()
    # The stack nodes run at the root: only the driver gets namespace:=<robot_ns>.
    assert 'runs under the driver namespace' not in entry
    assert 'pushed namespace' in entry


def test_the_entry_names_the_bare_section_kept_on_foxy():
    entry = node_key_entry()
    assert 'Foxy' in entry
    assert 'also keeps the bare `<node>` section' in entry
