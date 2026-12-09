"""field_size: the protective field's sizes in the control mux, changed for a session."""

from __future__ import annotations

import math
import time

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters

from dharma_bridge.utils.clients import Step

FIELD_SIZE = 'field_size'
SIZES = ('margin', 'remote_margin', 'lateral_margin', 'yaw_margin')  # field.<name> of the mux
LIMITS = {'margin': 2.0, 'remote_margin': 2.0, 'lateral_margin': 1.0, 'yaw_margin': 1.0}


def size_refusal(args: dict) -> str | None:
    """Return why field_size args are refused, or None: known names, numbers in range."""
    unknown = sorted(set(args) - set(SIZES))
    if unknown:
        return f'field_size knows {", ".join(SIZES)}, not {", ".join(unknown)}'
    for name, value in args.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return f'field_size {name} must be a number'
        if not math.isfinite(value) or not 0.0 <= value <= LIMITS[name]:
            return f'field_size {name} must be 0..{LIMITS[name]}'
    return None


def read_request() -> GetParameters.Request:
    """Return the request that reads the four sizes."""
    return GetParameters.Request(names=[f'field.{n}' for n in SIZES])


def read_values(response) -> dict | None:
    """Return the sizes of a GetParameters answer; None when one is not a double."""
    values = list(response.values)
    if len(values) != len(SIZES) or any(v.type != ParameterType.PARAMETER_DOUBLE for v in values):
        return None
    return {n: float(v.double_value) for n, v in zip(SIZES, values)}


def set_request(sizes: dict) -> SetParameters.Request:
    """Return the request that sets the given sizes (name -> value)."""
    params = []
    for name, value in sizes.items():
        val = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))
        params.append(Parameter(name=f'field.{name}', value=val))
    return SetParameters.Request(parameters=params)


def set_judged(response) -> tuple:
    """Return (ok, message) of a SetParameters answer: all set, or the mux's first reason."""
    results = list(response.results)
    for result in results:
        if not result.successful:
            return False, result.reason or 'refused by the control mux'
    return bool(results), 'protective field size set'


class FieldSize:
    """field_size {margin, remote_margin, lateral_margin, yaw_margin}: set for one session.

    Without arguments it only reads them. The answer carries the four sizes after the call. At
    the session's end the sizes before its first change are set back (fire and forget).
    """

    def __init__(self, commands, clients, log, mux_node: str, timeout: float):
        self._commands, self._clients, self._log = commands, clients, log
        self._mux, self._timeout = mux_node, timeout
        self.get_service = f'{mux_node}/get_parameters'
        self.set_service = f'{mux_node}/set_parameters'
        self._before: dict | None = None  # the sizes before the session's first change

    def handlers(self) -> dict:
        """Return the field_size handler, always offered: every stack has the mux."""
        return {FIELD_SIZE: self._run}

    def restore(self):
        """Set the sizes back to those before the session's changes, fire and forget."""
        before, self._before = self._before, None
        if before is None:
            return
        request = set_request(before)
        call = self._clients.call(
            SetParameters, self.set_service, request, self._timeout, time.monotonic()
        )
        if call is None:
            self._log.warning('protective field size not restored', reason='no control mux')
            return
        self._log.info('protective field size restored', **before)

    def _run(self, command, now: float):
        args = dict(command.args or {})
        refusal = size_refusal(args)
        if refusal is not None:
            self._commands.finish(command.id, False, refusal)
            return
        data: dict = {}  # the answer: the sizes after this command

        def read(response) -> tuple:
            current = read_values(response)
            if current is None:
                return False, f'{self._mux} has no field sizes'
            data.update(current, **args)
            if args and self._before is None:
                self._before = current
            return True, 'protective field size'

        def done(ok: bool, response):
            if args and ok:
                self._log.warning('protective field size set from the app', id=command.id, **args)

        steps = [Step(GetParameters, self.get_service, read_request(), judge=read)]
        if args:
            steps.append(
                Step(SetParameters, self.set_service, set_request(args), judge=set_judged)
            )
        self._commands.chain(command.id, steps, now, data, done=done)
