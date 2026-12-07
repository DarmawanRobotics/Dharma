"""Estimation commands of the handheld: localize, record the tags, reset the trip meter."""

from __future__ import annotations

from std_srvs.srv import Trigger

from dharma_bridge.utils.clients import Step

TRIP_RESET = 'trip_reset'  # offered only while the trip meter publishes odometry/trip
SERVICES = {
    'localize': 'localization/start',
    'record_tags': 'localization/record_tags',
    TRIP_RESET: 'odometry/trip_reset',
}
LONG = ('record_tags',)  # answered only after the recording: the long call timeout


def handlers(commands, long_timeout: float) -> dict:
    """Return the estimation command handlers."""

    def trigger(name: str):
        timeout = long_timeout if name in LONG else None

        def run(command, now: float):
            step = Step(Trigger, SERVICES[name], Trigger.Request())
            commands.chain(command.id, [step], now, timeout=timeout)

        return run

    return {name: trigger(name) for name in SERVICES}
