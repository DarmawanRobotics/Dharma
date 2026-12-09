"""The robot's own charge task: every charge_state but idle stands the bridge down."""

from __future__ import annotations

import pytest

from dharma_bridge.core.charge import charge_refusal, charge_task


@pytest.mark.parametrize('state', ['docking', 'charging', 'line_charging', 'undocking', 'error'])
def test_every_state_but_idle_is_a_task(state):
    """line_charging (a cable): the driver keeps its hands off too, nothing drives meanwhile."""
    assert charge_task(state)
    assert charge_refusal(state) == f"the robot's charge task runs ({state})"


@pytest.mark.parametrize('state', ['idle', ''])
def test_idle_or_unknown_is_none(state):
    assert not charge_task(state)
    assert charge_refusal(state) is None
