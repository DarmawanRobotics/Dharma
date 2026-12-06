"""docs/guide/Safety.md follows dharma_control: the hardware e-stop is a periodic signal."""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SAFETY = (ROOT / 'docs' / 'guide' / 'Safety.md').read_text(encoding='utf-8')


def test_hw_estop_is_a_periodic_signal_with_a_timeout():
    assert 'hw_estop_timeout_sec' in SAFETY
    assert 'hardware e-stop signal lost' in SAFETY


def test_use_hw_estop_is_explained():
    assert '`use_hw_estop: true`' in SAFETY


def fail_safe_sensing() -> str:
    """Return the body of the 'Fail-safe sensing' section."""
    return SAFETY.split('## Fail-safe sensing', 1)[1].split('\n## ', 1)[0]


def test_in_remote_a_sector_without_fresh_data_counts_as_blocked():
    section = ' '.join(fail_safe_sensing().split())
    assert 'a sector without fresh data counts as blocked' in section
    assert 'only toward the sectors it sees' in section
    assert 'a stale or fully blind scan allows no translation' in section
    assert 'turning in place' in section
