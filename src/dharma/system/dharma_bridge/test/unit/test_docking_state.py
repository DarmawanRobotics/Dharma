"""state.docking: docking/status in the app's words, a tag docking's phases folded in."""

from __future__ import annotations

import pytest

from dharma_bridge.core.config import BridgeConfig
from dharma_bridge.core.docking import (
    STATES,
    WORDS,
    DockingView,
    docking_fields,
    docking_view,
    mark_refusal,
)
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


THEN = 'dock_stop first, then mark the point in front of the dock'


@pytest.mark.parametrize(
    ('name', 'charge_state', 'refusal'),
    [
        ('IDLE', '', ''),
        ('IDLE', 'idle', ''),
        ('GOING', 'idle', ''),
        ('ALIGNING', '', ''),
        ('FAILED', 'idle', ''),
        ('PROGRAM', 'docking', f"the robot's charging program runs: {THEN}"),
        ('CHARGING', '', f"the robot's charging program runs: {THEN}"),  # tag: charge hooks
        ('DOCKED', 'charging', f'the robot is docked: {THEN}'),
        ('DOCKED', '', f'the robot is docked: {THEN}'),  # charge_state unknown (tag, M20)
        ('UNDOCKING', 'undocking',
         'the robot leaves the dock: wait for idle, then mark the point in front of the dock'),
        ('FAILED', 'error', f'the robot reports charge_state error: {THEN}'),
        ('IDLE', 'charging', f'the robot reports charge_state charging: {THEN}'),
    ],
)  # fmt: skip
def test_mark_dock_is_refused_on_or_at_the_dock(name, charge_state, refusal):
    """The charging point is the pose in front of the dock, not the dock itself."""
    assert mark_refusal(docking_view(name, 'm', False, charge_state)) == refusal


LEAVING = 'wait for idle, then mark the point in front of the dock'


@pytest.mark.parametrize(
    ('view', 'charge', 'refusal'),
    [
        (None, '', ''),
        (None, 'idle', ''),
        (None, 'charging', f'the robot reports charge_state charging: {THEN}'),
        (None, 'undocking', f'the robot reports charge_state undocking: {LEAVING}'),
        (docking_view('IDLE', 'm', False, ''), 'docking',
         f'the robot reports charge_state docking: {THEN}'),
        (docking_view('IDLE', 'm', False, 'idle'), 'idle', ''),
        (docking_view('DOCKED', 'm', True, 'charging'), 'charging',
         f'the robot is docked: {THEN}'),
    ],
    ids=['none', 'idle', 'charging', 'undocking', 'docking_node_without_word', 'both_idle',
         'docked'],
)  # fmt: skip
def test_mark_dock_follows_the_bridges_own_charge_state(view, charge, refusal):
    """drive.charge_state_topic (the stand-down) refuses too, with docking/status or without."""
    assert mark_refusal(view, charge) == refusal


def test_mark_dock_without_a_fresh_docking_status_is_not_refused():
    assert mark_refusal(None) == ''
    view = docking_view('DOCKED', 'docked: charging', True, 'charging')
    assert docking_fields(view) == {'state': 'docked', 'message': 'docked: charging',
                                    'charging': True}  # fmt: skip


def test_docking_parameters():
    config = build(BridgeConfig)
    assert (config.docking.status_timeout_sec, config.docking.pose_max_age_sec) == (3.0, 1.0)
    with pytest.raises(ConfigError):
        build(BridgeConfig, {'docking.status_timeout_sec': 0.1})
