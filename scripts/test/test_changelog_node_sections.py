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
    assert 'whatever namespace a product pushes' in entry


def test_on_foxy_the_entry_names_the_per_node_copies_of_dharma_utils():
    entry = node_key_entry()
    assert 'On Foxy, whose rcl skips `/**/<node>`, the per-node copies of `dharma_utils`' in entry
    assert 'dharma_utils.ros.launch.parameters()' in entry


def test_on_foxy_only_wait_still_is_named_for_the_root():
    entry = node_key_entry()
    # dharma_bringup #12 writes no bare <node> section: it names only wait_still's section
    # /odometry_gate (through defaults_file); other processes outside parameters() get nothing.
    assert 'bare `<node>`' not in entry
    assert '`wait_still` (node `odometry_gate`)' in entry
    assert '`/odometry_gate`' in entry
    assert '`dharma_utils.ros.launch.defaults_file()`' in entry
    assert 'other than `wait_still`, is not covered on Foxy' in entry


def test_the_entry_lines_fit_100_columns():
    text = (ROOT / 'CHANGELOG.md').read_text(encoding='utf-8')
    long = [n for n, line in enumerate(text.splitlines(), 1) if len(line) > 100]
    assert not long, f'CHANGELOG lines over 100 columns: {long}'
