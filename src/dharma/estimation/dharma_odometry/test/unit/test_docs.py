"""The docs describe the neutral defaults: external by default, the monitor watches odom_topic."""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_docs_do_not_call_fast_lio_the_default():
    text = (ROOT / 'docs' / 'README.md').read_text()
    assert 'by default' not in text.split('`external`')[0]
    assert 'monitors `/Odometry`' not in text
    assert '`odom_topic`' in text


def test_monitor_states_name_odom_topic():
    """The state table and the interfaces name the parameter, not FAST-LIO's topic."""
    lines = (ROOT / 'README.md').read_text().splitlines()
    rows = [line for line in lines if line.startswith(('| `INITIALIZING`', '| `LOST`'))]
    assert len(rows) == 2
    for row in rows:
        assert '/Odometry' not in row and '`odom_topic`' in row
    assert not any(line.startswith('| `/Odometry`') for line in lines)
