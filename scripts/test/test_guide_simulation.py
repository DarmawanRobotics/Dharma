"""The simulator docs say that the bringup localizes from a tag, without the true initial pose."""

from __future__ import annotations

from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
FILES = (
    ROOT / 'docs' / 'guide' / 'Simulation.md',
    ROOT / 'docs' / 'guide' / 'Getting-Started.md',
)  # the template's config/sim.yaml is empty: dharma_sim's config/stack.yaml configures the stack
# The bringup no longer asks dharma_sim for the true pose; mall_loop has a tag at the start.
WRONG = (
    'initial_pose_hz: 1.0` under',
    'initial_pose_hz: 1.0\n',
    'has the simulator send its true pose',
    'has no tag in view',
)


def flat(file: Path) -> str:
    return ' '.join(file.read_text(encoding='utf-8').lstrip('# ').split()).replace(' # ', ' ')


@pytest.mark.parametrize('file', FILES, ids=lambda f: f.name)
def test_the_bringup_is_not_said_to_send_the_true_pose(file):
    text = file.read_text(encoding='utf-8')
    assert not [w for w in WRONG if w in text or w in flat(file)]


@pytest.mark.parametrize('file', FILES, ids=lambda f: f.name)
def test_the_tag_in_view_of_the_start_pose_is_named(file):
    text = flat(file)
    assert 'tag in view of the start pose' in text
    assert 'patrol_start' in text
