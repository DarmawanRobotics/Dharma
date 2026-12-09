"""Stack messages to the plain snapshots of core/ (no logic beyond naming and units)."""

from __future__ import annotations

import math

from dharma_bridge.core.drive import Control
from dharma_bridge.core.state import (
    Battery,
    ControlView,
    HealthView,
    LocalizationView,
    NavView,
    Trip,
)
from dharma_interfaces.msg import (
    ControlStatus,
    HealthStatus,
    LocalizationStatus,
    NavigationStatus,
)
from dharma_utils.ros.time import to_sec

FIELDS = {
    ControlStatus.FIELD_OFF: 'off',
    ControlStatus.FIELD_CLEAR: 'clear',
    ControlStatus.FIELD_LIMITED: 'limited',
    ControlStatus.FIELD_STOP: 'stop',
    ControlStatus.FIELD_STALE: 'stale',
    ControlStatus.FIELD_BLIND: 'blind',
}
NAV_STATES = {
    getattr(NavigationStatus, n): n
    for n in (
        'INACTIVE', 'JOINING', 'FOLLOWING', 'APPROACHING', 'DWELLING', 'PAUSED', 'BLOCKED',
        'OFF_PATH', 'GOAL_REACHED', 'FAILED',
    )
}  # fmt: skip
LOCALIZATION = {
    LocalizationStatus.NONE: 'none',
    LocalizationStatus.LOCALIZED: 'localized',
    LocalizationStatus.UNCERTAIN: 'uncertain',
}


def mode_word(msg: ControlStatus) -> str:
    """Return auto or remote."""
    return 'remote' if msg.mode == ControlStatus.MODE_REMOTE else 'auto'


def control_view(msg: ControlStatus) -> ControlView:
    """Return control/status in words."""
    return ControlView(
        mode_word(msg),
        msg.remote_source,
        bool(msg.estop),
        tuple(msg.estop_reasons),
        bool(msg.armed),
        FIELDS.get(msg.field, 'off'),
        msg.docking_source,
    )


def control(msg: ControlStatus, received: float) -> Control:
    """Return control/status for the stick gate, with its monotonic arrival time."""
    return Control(mode_word(msg), msg.remote_source, bool(msg.estop), bool(msg.armed), received)


def nav_view(msg: NavigationStatus) -> NavView:
    """Return navigation/status in words."""
    state = NAV_STATES.get(msg.state, 'INACTIVE')
    return NavView(state, int(msg.count), msg.message, tuple(msg.pause_reasons))


def localization_view(msg: LocalizationStatus) -> LocalizationView:
    """Return localization/status in words, with its message."""
    state = LOCALIZATION.get(msg.state, 'none')
    return LocalizationView(state, msg.source, msg.message, float(msg.since_correction))


def health_view(msg: HealthStatus) -> HealthView:
    """Return health/status."""
    return HealthView(msg.level == HealthStatus.OK, tuple(msg.issues))


def battery(msg) -> Battery:
    """Return the Battery of a sensor_msgs/BatteryState, in the app's units (percent)."""
    pct = msg.percentage * 100.0 if math.isfinite(msg.percentage) else None
    return Battery(pct, msg.voltage, msg.current, msg.temperature)


def trip(msg) -> Trip:
    """Return the Trip of a dharma_interfaces/TripStatus."""
    since = to_sec(msg.since)
    return Trip(msg.distance, msg.moving_sec, msg.speed, msg.average, msg.max_speed, since)


def twist(msg) -> tuple:
    """Return (vx, vy, wz) of a Twist."""
    return (msg.linear.x, msg.linear.y, msg.angular.z)
