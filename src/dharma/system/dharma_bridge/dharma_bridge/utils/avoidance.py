"""remote_avoidance: field.in_remote of the control mux, switched for a session, then restored."""

from __future__ import annotations

import functools
import time

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters

from dharma_bridge.core.commands import remote_avoidance_refusal
from dharma_bridge.utils.clients import Step
from dharma_bridge.utils.navigation import judged

REMOTE_AVOIDANCE = 'remote_avoidance'
PARAMETER = 'field.in_remote'  # of the control mux: obstacle avoidance in REMOTE


def read_request() -> GetParameters.Request:
    """Return the request that reads field.in_remote."""
    return GetParameters.Request(names=[PARAMETER])


def set_request(on: bool) -> SetParameters.Request:
    """Return the request that sets field.in_remote to on."""
    value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=bool(on))
    return SetParameters.Request(parameters=[Parameter(name=PARAMETER, value=value)])


def read_value(response) -> bool | None:
    """Return field.in_remote of a GetParameters answer; None when it holds no bool."""
    values = list(response.values)
    if len(values) != 1 or values[0].type != ParameterType.PARAMETER_BOOL:
        return None
    return bool(values[0].bool_value)


def switched(on: bool) -> str:
    """Return the answer of a switch: remote obstacle avoidance on or off."""
    return f'remote obstacle avoidance {"on" if on else "off"}'


def set_judged(response, on: bool) -> tuple:
    """Return (ok, message) of the SetParameters answer: the switch, or the mux's reason."""
    ok, reason = judged(response)
    return ok, switched(on) if ok else reason


class RemoteAvoidance:
    """remote_avoidance {on}: field.in_remote of the mux for one session, restored at its end."""

    def __init__(self, commands, clients, log, mux_node: str, timeout: float):
        self._commands, self._clients, self._log = commands, clients, log
        self._mux, self._timeout = mux_node, timeout
        self.get_service = f'{mux_node}/get_parameters'
        self.set_service = f'{mux_node}/set_parameters'
        self._before: bool | None = None  # field.in_remote before the session's first change
        self._changes = 0  # changes sent this session that the mux has not refused

    def handlers(self) -> dict:
        """Return the remote_avoidance handler, always offered: every stack has the mux."""
        return {REMOTE_AVOIDANCE: self._run}

    def restore(self):
        """Set field.in_remote back to its value before the session's changes, fire and forget."""
        before, self._before, self._changes = self._before, None, 0
        if before is None:
            return
        request = set_request(before)
        timeout, now = self._timeout, time.monotonic()
        call = self._clients.call(SetParameters, self.set_service, request, timeout, now)
        if call is None:
            reason = f'{self.set_service} is not available'
            self._log.warning('remote obstacle avoidance not restored', on=before, reason=reason)
            return
        self._log.info('remote obstacle avoidance restored', on=before)

    def _run(self, command, now: float):
        on = command.args.get('on')
        refusal = remote_avoidance_refusal(on)
        if refusal is not None:
            self._commands.finish(command.id, False, refusal)
            return
        sent = []  # this command's change, counted from before its set leaves

        def read(response) -> tuple:
            current = read_value(response)
            if current is None:
                return False, f'{self._mux} has no {PARAMETER}'
            if current != on:  # counted now: a session ending during the set restores it too
                if self._before is None:
                    self._before = current
                self._changes += 1
                sent.append(True)
            return True, ''

        def done(ok: bool, response):
            if sent and not ok and response is not None:  # refused by the mux: nothing changed
                self._changes -= 1
                if not self._changes:
                    self._before = None
            if ok:
                log = self._log.info if on else self._log.warning
                log(switched(on), id=command.id)

        steps = [
            Step(GetParameters, self.get_service, read_request(), judge=read),
            Step(
                SetParameters,
                self.set_service,
                set_request(on),
                judge=functools.partial(set_judged, on=on),
            ),
        ]
        self._commands.chain(command.id, steps, now, {'on': on}, done=done)
