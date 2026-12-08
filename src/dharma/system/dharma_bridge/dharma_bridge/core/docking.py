"""docking/status in the app's words: state.docking = {state, message, charging}."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_bridge.core.charge import charge_task

STATES = ('idle', 'going', 'aligning', 'program', 'docked', 'undocking', 'failed')
WORDS = {  # DockingStatus state name -> the app's word; a tag docking's phases fold in
    'IDLE': 'idle',
    'GOING': 'going',
    'APPROACHING': 'going',
    'BACKING_OFF': 'going',
    'ALIGNING': 'aligning',
    'SEARCHING': 'aligning',
    'CENTERING': 'aligning',
    'SETTLING': 'aligning',
    'ENGAGING': 'aligning',
    'PROGRAM': 'program',
    'CHARGING': 'program',
    'DOCKED': 'docked',
    'UNDOCKING': 'undocking',
    'FAILED': 'failed',
}
ON_DOCK = {  # the app's word -> why the robot stands on or at the dock, past its charging point
    'program': "the robot's charging program runs",
    'docked': 'the robot is docked',
    'undocking': 'the robot leaves the dock',
}


@dataclass(frozen=True)
class DockingView:
    """docking/status as the app reads it: one of STATES, the message, charging."""

    state: str
    message: str
    charging: bool
    charge_state: str = ''  # the driver's charge_state ('' unknown); not in state.docking


def docking_view(name: str, message: str, charging: bool, charge_state: str = '') -> DockingView:
    """Return the view of a DockingStatus state name (an unknown name: idle)."""
    return DockingView(WORDS.get(name, 'idle'), message, bool(charging), charge_state)


def mark_refusal(view: DockingView | None, charge: str = '') -> str:
    """Return why mark_dock is refused while the robot is on or at the dock, or ''."""
    # The charging point is the pose in front of the dock, where the robot's own program takes
    # over: marked on the dock, dock_start would drive Dharma's navigation onto the dock itself.
    # charge: the bridge's own charge_state (drive.charge_state_topic; '' not read), for a
    # docking/status that is stale or has none.
    state = view.state if view is not None else ''
    word = view.charge_state if view is not None and charge_task(view.charge_state) else charge
    why = ON_DOCK.get(state, '')
    if not why and charge_task(word):
        why = f'the robot reports charge_state {word}'
    if not why:
        return ''
    then = 'wait for idle' if 'undocking' in (state, word) else 'dock_stop first'
    return f'{why}: {then}, then mark the point in front of the dock'


def docking_fields(view: DockingView) -> dict:
    """Return the state.docking object."""
    return {'state': view.state, 'message': view.message, 'charging': view.charging}
