"""state.docking: docking/status in the app's words, a tag docking's phases folded in."""

from __future__ import annotations

import pytest

from dharma_bridge.core.config import BridgeConfig
from dharma_bridge.core.docking import STATES, WORDS, DockingView, docking_fields, docking_view
from dharma_bridge.core.state import Snapshot, state_json
from dharma_utils.config import ConfigError, build


@pytest.mark.parametrize(
    ('name', 'word'),
    [
        ('IDLE', 'idle'),
        ('GOING', 'going'),
        ('APPROACHING', 'going'),
        ('BACKING_OFF', 'going'),
        ('ALIGNING', 'aligning'),
        ('SEARCHING', 'aligning'),
        ('CENTERING', 'aligning'),
        ('SETTLING', 'aligning'),
        ('ENGAGING', 'aligning'),
        ('PROGRAM', 'program'),
        ('CHARGING', 'program'),
        ('DOCKED', 'docked'),
        ('UNDOCKING', 'undocking'),
        ('FAILED', 'failed'),
        ('SOMETHING_NEW', 'idle'),
    ],
)
def test_state_words(name, word):
    assert docking_view(name, 'm', 1).state == word


def test_every_word_is_one_of_the_apps_states():
    assert set(WORDS.values()) == set(STATES)


def test_state_has_docking_only_while_docking_node_reports():
    assert 'docking' not in state_json(Snapshot(seq=1, source='handheld'))
    view = DockingView('docked', 'docked: charging', True)
    state = state_json(Snapshot(seq=2, source='handheld', docking=view))
    assert state['docking'] == {'state': 'docked', 'message': 'docked: charging', 'charging': True}
    assert docking_fields(docking_view('FAILED', 'no charging point', 0)) == {
        'state': 'failed', 'message': 'no charging point', 'charging': False}  # fmt: skip


def test_docking_parameters():
    config = build(BridgeConfig)
    assert (config.docking.status_timeout_sec, config.docking.pose_max_age_sec) == (3.0, 1.0)
    with pytest.raises(ConfigError):
        build(BridgeConfig, {'docking.status_timeout_sec': 0.1})
