"""Named commands of the live session: a closed list, each answered once per id."""

from __future__ import annotations

from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger

from dharma_bridge.core.commands import Ledger
from dharma_bridge.core.estop import DONE, ENGAGE, FAILED, EstopJob
from dharma_bridge.utils.clients import Clients
from dharma_utils.ros import COMMAND, EVENTS


class Commands:
    """Dispatch commands to the stack and send their answers over the link."""

    def __init__(self, node, link, inputs, config):
        self._node, self._link, self._inputs, self._cfg = node, link, inputs, config
        self.source = config.drive.source
        self.ledger = Ledger()
        self._jobs: list = []  # (job, poll function)
        self._clients = Clients(node)
        self._cmd_pub = node.create_publisher(
            Twist, f'control/remote/{self.source}/cmd_vel', COMMAND
        )
        self._estop_pub = node.create_publisher(String, 'control/estop_request', EVENTS)
        self._handlers = {'estop': self._estop}

    def offered(self) -> list:
        """Return the command names for the welcome."""
        return list(self._handlers)

    def reset(self):
        """Forget the answers and the running commands (a new session)."""
        self.ledger = Ledger()
        self._jobs = []

    def zero(self):
        """Publish one zero command for this bridge's source."""
        self._cmd_pub.publish(Twist())

    def on_command(self, command, now: float):
        """Answer a command once per id: repeat the known answer or run it."""
        repeat = self.ledger.answer(command.id)
        if repeat is not None:
            self._link.send(repeat)
            return
        handler = self._handlers.get(command.name)
        if handler is None:
            self.finish(command.id, False, 'unknown command')
            return
        handler(command, now)

    def tick(self, now: float):
        """Poll the running commands."""
        for job, poll in list(self._jobs):
            if poll(job, now):
                self._jobs.remove((job, poll))

    def running(self, cid: int, job, poll):
        """Answer 'running' and poll job until poll(job, now) returns True."""
        self.ledger.begin(cid)
        self._link.send(self.ledger.answer(cid))
        self._jobs.append((job, poll))

    def finish(self, cid: int, ok: bool, msg: str, data=None):
        """Send and remember the termination of a command."""
        self._link.send(self.ledger.finish(cid, ok, msg, data))

    # estop --------------------------------------------------------------------------------

    def _estop(self, command, now: float):
        self.zero()
        self._estop_pub.publish(String(data=self.source))
        self._node.log.error('E-STOP requested by the handheld', id=command.id)
        self.running(command.id, EstopJob(command.id, now), self._poll_estop)

    def _poll_estop(self, job: EstopJob, now: float) -> bool:
        control = self._inputs.control
        step = job.poll(now, engaged=control is not None and control.estop)
        if step == ENGAGE:
            timeout = self._cfg.commands.call_timeout_sec
            call = self._clients.call(
                Trigger, 'control/estop/engage', Trigger.Request(), timeout, now
            )
            self._node.log.warning(
                'e-stop not confirmed, calling the engage service', sent=bool(call)
            )
        elif step == DONE:
            self.finish(job.cid, True, 'e-stop engaged')
        elif step == FAILED:
            self.finish(job.cid, False, 'e-stop not confirmed by control/status')
        return step in (DONE, FAILED)
