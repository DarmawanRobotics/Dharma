"""Estimation commands of the handheld: localize, record the tags and the docked pose, trip."""

from __future__ import annotations

from std_srvs.srv import Trigger

from dharma_bridge.utils.clients import Step

TRIP_RESET = 'trip_reset'  # offered only while the trip meter publishes odometry/trip
DOCK_POSE = ('record_dock_pose', 'clear_dock_pose')  # offered while localization records it
SERVICES = {
    'localize': 'localization/start',
    'record_tags': 'localization/record_tags',
    TRIP_RESET: 'odometry/trip_reset',
    'record_dock_pose': 'localization/record_dock_pose',
    'clear_dock_pose': 'site/clear_dock_pose',
}
LONG = ('record_tags', 'record_dock_pose')  # answered after their recording: the long timeout


def handlers(commands, long_timeout: float) -> dict:
    """Return the estimation command handlers."""

    def trigger(name: str):
        timeout = long_timeout if name in LONG else None

        def run(command, now: float):
            step = Step(Trigger, SERVICES[name], Trigger.Request())
            commands.chain(command.id, [step], now, timeout=timeout)

        return run

    return {name: trigger(name) for name in SERVICES}
