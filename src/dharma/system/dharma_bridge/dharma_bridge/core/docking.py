"""docking/status in the app's words: state.docking = {state, message, charging}."""

from __future__ import annotations

from dataclasses import dataclass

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


@dataclass(frozen=True)
class DockingView:
    """docking/status as the app reads it: one of STATES, the message, charging."""

    state: str
    message: str
    charging: bool


def docking_view(name: str, message: str, charging: bool) -> DockingView:
    """Return the view of a DockingStatus state name (an unknown name: idle)."""
    return DockingView(WORDS.get(name, 'idle'), message, bool(charging))


def docking_fields(view: DockingView) -> dict:
    """Return the state.docking object."""
    return {'state': view.state, 'message': view.message, 'charging': view.charging}
