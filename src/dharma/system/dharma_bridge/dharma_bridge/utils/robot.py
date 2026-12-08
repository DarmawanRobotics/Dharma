"""Robot commands of the handheld: the driver's own std_srvs/Trigger services, a closed list."""

from __future__ import annotations

from std_srvs.srv import Trigger

from dharma_bridge.core.commands import Command, robot_command_refusal
from dharma_bridge.utils.clients import Step
from dharma_utils.robot import Driver

ROBOT_COMMAND = 'robot_command'
DRIVER_ESTOP = 'emergency_stop'  # the driver's soft stop: Dharma's e-stop is requested too


class RobotCommands:
    """robot_command {name}: call <robot.driver.namespace>/<name> for a listed name only."""

    def __init__(self, commands, log, namespace: str, names, timeout: float):
        self._commands, self._log = commands, log
        self._namespace, self._timeout = namespace, timeout
        self.names = tuple(names)

    def service(self, name: str) -> str:
        """Return the absolute service name of a robot command."""
        return Driver.resolve(self._namespace, name)

    def handlers(self) -> dict:
        """Return the robot_command handler; none when the robot lists no command."""
        return {ROBOT_COMMAND: self._run} if self.names else {}

    def by_name(self, command: Command, handlers) -> Command:
        """Return robot_command {name} for a listed name sent as the command's own name."""
        # the handheld app sends a name of the welcome's robot_commands as the command itself
        # ({"name": "stand_up"}); a bridge command of the same name stays the bridge's
        if command.name in handlers or command.name not in self.names:
            return command
        return Command(command.id, ROBOT_COMMAND, {'name': command.name})

    def any_status(self, command) -> bool:
        """Return True for the listed emergency_stop: accepted while control/status is stale."""
        return DRIVER_ESTOP in self.names and command.args.get('name') == DRIVER_ESTOP

    def emergency_stop(self, cid: int, now: float, data=None):
        """Request Dharma's e-stop, then call the driver's emergency_stop: it answers cid."""
        self._commands.estop_alongside(cid, now)  # never instead of Dharma's own e-stop
        self._call(cid, DRIVER_ESTOP, now, data)

    def _run(self, command, now: float):
        name = command.args.get('name')
        refusal = robot_command_refusal(name, self.names)
        if refusal is not None:
            self._commands.finish(command.id, False, refusal)
        elif name == DRIVER_ESTOP:
            self.emergency_stop(command.id, now, {'name': name})
        else:
            self._call(command.id, name, now, {'name': name})

    def _call(self, cid: int, name: str, now: float, data):
        service = self.service(name)
        self._log.info('robot_command', name=name, service=service, id=cid)
        step = Step(Trigger, service, Trigger.Request())
        self._commands.chain(cid, [step], now, data, timeout=self._timeout)
