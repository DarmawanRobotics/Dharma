"""The driver's charge_state: the bridge stands down while the robot's own charge task runs."""

from __future__ import annotations

IDLE = 'idle'  # the driver's charge_state while no charge task runs


def charge_task(state: str) -> bool:
    """Return True while charge_state names a task: anything but idle ('' not known: False)."""
    return bool(state) and state != IDLE


def charge_refusal(state: str) -> str | None:
    """Return why sticks and navigation wait while the robot's charge task runs, or None."""
    return f"the robot's charge task runs ({state})" if charge_task(state) else None
