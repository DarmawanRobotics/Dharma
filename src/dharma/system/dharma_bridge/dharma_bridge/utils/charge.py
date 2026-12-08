"""The robot's own charge task: navigation paused once when it begins, logged when it ends."""

from __future__ import annotations

from std_srvs.srv import Trigger

from dharma_bridge.core.charge import charge_task
from dharma_utils.ros.convert import response_success

PAUSE = 'navigation/pause'


class ChargeWatch:
    """Follow the driver's charge_state (Inputs.charge) and pause navigation when a task begins."""

    def __init__(self, inputs, clients, log, timeout: float):
        self._inputs, self._clients, self._log, self._timeout = inputs, clients, log, timeout
        self._charging = False
        self._call = None  # navigation/pause in flight

    def tick(self, now: float):
        """Call navigation/pause once when a charge task begins; log when it ends."""
        state = self._inputs.charge
        charging = charge_task(state)
        if charging and not self._charging:
            self._log.warning(
                "the robot's charge task runs: sticks dropped, navigation paused", charge=state
            )
            self._call = self._clients.call(Trigger, PAUSE, Trigger.Request(), self._timeout, now)
            if self._call is None:
                self._log.info(f'{PAUSE} is not available: no route to pause')
        elif self._charging and not charging:
            self._log.info(
                "the robot's charge task is over: sticks forwarded, routes wait for nav_resume",
                charge=state,
            )
        self._charging = charging
        self._poll(now)

    def _poll(self, now: float):
        if self._call is None:
            return
        finished, response = self._call.poll(now)
        if not finished:
            return
        self._call = None
        ok, message = (False, 'no answer') if response is None else response_success(response)
        if not ok:
            self._log.warning(f'{PAUSE} failed', reason=message)
