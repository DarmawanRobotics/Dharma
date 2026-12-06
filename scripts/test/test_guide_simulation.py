"""The simulator docs say why the bringup sends the true initial pose, and that it is temporary."""

from __future__ import annotations

from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
FILES = (
    ROOT / 'docs' / 'guide' / 'Simulation.md',
    ROOT / 'src' / 'robot_bringup' / 'config' / 'sim.yaml',
)
# dharma_sim 0.2.0 still sends the true initial pose by default.
WRONG = ("dharma_sim's default is 0", 'dharma_sim` sends no initial pose by default')


@pytest.mark.parametrize('file', FILES, ids=lambda f: f.name)
def test_dharma_sim_default_is_not_claimed_off(file):
    text = ' '.join(file.read_text(encoding='utf-8').split())
    assert not [w for w in WRONG if w in text]


@pytest.mark.parametrize('file', FILES, ids=lambda f: f.name)
def test_the_override_waits_for_a_tag_at_the_start_pose(file):
    text = ' '.join(file.read_text(encoding='utf-8').lstrip('# ').split()).replace(' # ', ' ')
    assert 'tag in view of the start pose' in text
