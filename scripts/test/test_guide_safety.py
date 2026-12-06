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


def test_in_remote_turning_is_limited_toward_sectors_without_data():
    """S9 (owner, 2026-12-06): a corner may not swing into a side nobody sees."""
    section = ' '.join(fail_safe_sensing().split())
    assert 'turns in place only while no corner of the body swings into such a sector' in section


def test_in_remote_a_stale_or_fully_blind_scan_allows_no_motion():
    section = ' '.join(fail_safe_sensing().split())
    assert 'a stale or fully blind scan allows no motion at all' in section
    assert 'only turning in place' not in section


def test_remote_obstacle_avoidance_is_a_per_robot_switch():
    """Off for robots without rear coverage: e-stop and speed limits stay, with a lasting WARN."""
    section = ' '.join(fail_safe_sensing().split())
    assert '`field.in_remote`' in section
    assert 'robots without rear coverage' in section
    assert 'the e-stop and the speed limits stay' in section
    assert 'control_mux: remote obstacle avoidance' in section
