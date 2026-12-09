"""Navigation commands of the handheld, the patrol speed and the path controller."""

from __future__ import annotations

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from std_srvs.srv import Trigger

from dharma_bridge.core.commands import speed_refusal
from dharma_bridge.core.controller import controller_refusal
from dharma_bridge.core.state import Speed
from dharma_bridge.utils.clients import Step
from dharma_utils.ros.convert import parameter_number

SPEED_NAMES = ('speed.cruise', 'speed.min_speed', 'speed.approach_speed')
PERIOD_SEC = 1.0  # how often the follower's speed parameters are read
STALE_SEC = 3.0  # no answer for this long: the speed is unknown
ACTIONS = ('start', 'stop', 'pause', 'resume')
DRIVING = ('start', 'resume')  # refused while the robot's own charge task runs


class SpeedWatch:
    """Read speed.cruise and its lower bounds from the follower, set speed.cruise."""

    def __init__(self, clients, follower: str, max_vx: float, timeout: float):
        self._clients, self._follower = clients, follower
        self._max_vx, self._timeout = max_vx, timeout
        self.speed: Speed | None = None
        self._call = None
        self._next = 0.0
        self._heard: float | None = None

    def tick(self, now: float):
        """Poll the read in flight and start the next one."""
        if self._call is not None:
            finished, response = self._call.poll(now)
            if finished:
                self._call = None
                self._take(response, now)
        if self._heard is not None and now - self._heard > STALE_SEC:
            self.speed, self._heard = None, None
        if self._call is None and now >= self._next:
            self._next = now + PERIOD_SEC
            request = GetParameters.Request(names=list(SPEED_NAMES))
            name = f'{self._follower}/get_parameters'
            self._call = self._clients.call(GetParameters, name, request, self._timeout, now)

    def refresh(self):
        """Read again at the next tick."""
        self._next = 0.0

    def _take(self, response, now: float):
        values = [parameter_number(v) for v in response.values] if response is not None else []
        if len(values) != len(SPEED_NAMES) or None in values:
            return
        cruise, min_speed, approach = values
        self.speed = Speed(cruise, max(min_speed, approach, 0.01), self._max_vx)
        self._heard = now

    def set_controller(self, name: str) -> Step:
        """Return the step that sets the follower's controller (it refuses one it cannot run)."""
        value_msg = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=name)
        request = SetParameters.Request(parameters=[Parameter(name='controller', value=value_msg)])
        return Step(SetParameters, f'{self._follower}/set_parameters', request, judge=judged)

    def set_cruise(self, value: float) -> Step:
        """Return the step that sets speed.cruise."""
        value_msg = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))
        request = SetParameters.Request(
            parameters=[Parameter(name=SPEED_NAMES[0], value=value_msg)]
        )
        return Step(SetParameters, f'{self._follower}/set_parameters', request, judge=judged)


def judged(response) -> tuple:
    """Return (ok, reason) of a SetParameters answer for one parameter."""
    results = list(response.results)
    if len(results) != 1:
        return False, 'unexpected answer'
    return bool(results[0].successful), results[0].reason


def handlers(commands, watch: SpeedWatch, inputs) -> dict:
    """Return the navigation command handlers (inputs: the status topics)."""

    def action(name: str):
        def run(command, now: float):
            refusal = commands.charge_refusal() if name in DRIVING else None
            if refusal is not None:
                commands.finish(command.id, False, refusal)
                return
            step = Step(Trigger, f'navigation/{name}', Trigger.Request())
            commands.chain(command.id, [step], now)

        return run

    def nav_speed(command, now: float):
        value = command.args.get('speed')
        refusal = speed_refusal(value, watch.speed)
        if refusal is not None:
            commands.finish(command.id, False, refusal)
            return
        watch.refresh()
        commands.chain(command.id, [watch.set_cruise(value)], now, {'speed': float(value)})

    def set_controller(command, now: float):
        name, view = command.args.get('name'), inputs.controller
        refusal = controller_refusal(name, view, inputs.nav.state if inputs.nav else None)
        if refusal is not None:
            commands.finish(command.id, False, refusal)
            return
        if name == view.controller:
            commands.finish(command.id, True, f'{name} drives already', {'controller': name})
            return
        commands.chain(command.id, [watch.set_controller(name)], now, {'controller': name})

    table = {f'nav_{name}': action(name) for name in ACTIONS}
    table['nav_speed'] = nav_speed
    table['set_controller'] = set_controller
    return table
