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
