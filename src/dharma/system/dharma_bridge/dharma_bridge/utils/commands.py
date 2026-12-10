"""Named commands of the live session: a closed list, each answered once per id."""

from __future__ import annotations

from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger

from dharma_bridge.core.charge import charge_refusal, charge_task
from dharma_bridge.core.commands import DRIVER_ESTOP, ROBOT_COMMAND, Ledger
from dharma_bridge.core.drive import ZERO, mode_refusal
from dharma_bridge.core.estop import DONE, ENGAGE, FAILED, EstopJob, release_refusal
from dharma_bridge.utils import estimation, navigation
from dharma_bridge.utils.avoidance import RemoteAvoidance
from dharma_bridge.utils.charge import ChargeWatch
from dharma_bridge.utils.clients import Chain, Clients, Step
from dharma_bridge.utils.docking import NAMES as DOCK_COMMANDS
from dharma_bridge.utils.docking import DockCommands
from dharma_bridge.utils.features import Features
from dharma_bridge.utils.field_size import FieldSize
from dharma_bridge.utils.patrol import NAME as DOCK_PATROL
from dharma_bridge.utils.patrol import DockPatrols
from dharma_bridge.utils.robot import RobotCommands
from dharma_bridge.utils.routes import Routes
from dharma_bridge.utils.sites import Sites
from dharma_bridge.utils.tags import TagCommands
from dharma_interfaces.srv import SetMode
from dharma_utils.ros import COMMAND, EVENTS

ANY_STATUS = ('estop',)  # accepted while control/status is missing or stale
INTERNAL_ERROR = 'internal error'  # the answer of a command whose code raised


class Commands:
    """Dispatch commands to the stack and send their answers over the link."""

    def __init__(self, node, link, inputs, drive, config, driver_namespace: str = ''):
        self._node, self._link, self._inputs, self._cfg = node, link, inputs, config
        self._drive = drive
        self.source = config.drive.source
        self.ledger = Ledger()
        self._jobs: list = []  # (command id or None once unanswered, job, poll function)
        self._clients = Clients(node)
        self._cmd_pub = node.create_publisher(
            Twist, f'control/remote/{self.source}/cmd_vel', COMMAND
        )
        self._estop_pub = node.create_publisher(String, 'control/estop_request', EVENTS)
        self._handlers = {
            'estop': self._estop,
            'estop_release': self._estop_release,
            'set_mode': self._set_mode,
        }
        cmd_cfg = config.commands
        self.avoidance = RemoteAvoidance(
            self, self._clients, node.log, cmd_cfg.mux_node, cmd_cfg.call_timeout_sec
        )
        self._handlers.update(self.avoidance.handlers())
        self.field_size = FieldSize(self, self._clients, node.log, cmd_cfg)
        self._handlers.update(self.field_size.handlers())
        self.features = Features(node, self, inputs, self._clients, cmd_cfg)  # welcome: if any
        self._handlers.update(self.features.handlers())
        self.speed = navigation.SpeedWatch(
            self._clients, cmd_cfg.follower_node, drive.limits[0], cmd_cfg.call_timeout_sec
        )
        self.charge = ChargeWatch(inputs, self._clients, node.log, cmd_cfg.call_timeout_sec)
        self._handlers.update(navigation.handlers(self, self.speed, inputs))
        self.routes = Routes(node, self, link, config)
        self._handlers.update(self.routes.handlers())
        self._handlers.update(estimation.handlers(self, cmd_cfg.long_call_timeout_sec))
        self.sites = Sites(node, self, link, inputs, config)
        self._handlers.update(self.sites.handlers(self._handlers))
        self.tags = TagCommands(node, self, self.sites, inputs, config)
        self._handlers.update(self.tags.handlers())
        robot_cfg = (cmd_cfg.robot_commands, cmd_cfg.robot_call_timeout_sec)
        self.robot = RobotCommands(self, node.log, driver_namespace, *robot_cfg)
        self._handlers.update(self.robot.handlers())
        self.docking = DockCommands(node, self, inputs, config)
        self._handlers.update(self.docking.handlers())
        self.patrol = DockPatrols(node, self, inputs, drive, config)
        self._handlers.update(self.patrol.handlers(self._handlers))
        if DRIVER_ESTOP in self.robot.names or config.drive.charge_state_topic:
            # made at start: a STOP creates no entity and waits for no discovery
            self._clients.client(Trigger, self.robot.service(DRIVER_ESTOP))
        # made at start: the welcome offers the docked pose while localization records it
        self._dock_pose = self._clients.client(Trigger, estimation.SERVICES['record_dock_pose'])

    def offered(self) -> list:
        """Return the command names for the welcome; trip_reset, docking, dock pose if they run."""
        hidden = () if self._inputs.trip is not None else (estimation.TRIP_RESET,)
        hidden += self.features.hidden()  # none of make_room, retreat, side_camera here
        if not self.docking.available:
            hidden += (*DOCK_COMMANDS, DOCK_PATROL)
        if not self._dock_pose.service_is_ready():  # localization runs without dock.enabled
            hidden += estimation.DOCK_POSE
        return [name for name in self._handlers if name not in hidden]

    def reset(self):
        """End the session: forget answers and commands (e-stop, dock patrol run on), restore."""
        self.ledger = Ledger()
        self._jobs = [
            (None, job, self._poll_estop_unanswered)
            for _, job, _ in self._jobs
            if isinstance(job, EstopJob)
        ]
        self.routes.loads.abandon()  # a load_route chain dropped here never sees its answer
        self.sites.abandon()  # a site change or record_tags runs on unanswered, to lift its hold
        self.avoidance.restore()

    def zero(self):
        """Publish one zero command for this bridge's source."""
        self.drive(ZERO)

    def drive(self, cmd: tuple):
        """Publish one command (vx, vy, wz) for this bridge's source."""
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = (float(v) for v in cmd)
        self._cmd_pub.publish(msg)

    def on_command(self, command, now: float):
        """Answer a command once per id: repeat the known answer or run it."""
        repeat = self.ledger.answer(command.id)
        if repeat is not None:
            self._link.send(repeat)
            return
        command = self.robot.by_name(command, self._handlers)
        handler = self._handlers.get(command.name)
        if handler is None:
            self.finish(command.id, False, 'unknown command')
            return
        any_status = command.name in ANY_STATUS or (
            command.name == ROBOT_COMMAND and self.robot.any_status(command)
        )
        if not any_status and not self._drive.status_fresh(now):
            stale = self._drive.control is not None
            self.finish(
                command.id, False, 'control status stale' if stale else 'no control status'
            )
            return
        try:
            handler(command, now)
        except Exception:
            self._node.log.exception(f'{command.name} failed', id=command.id)
            self.finish(command.id, False, INTERNAL_ERROR)

    def state_parts(self, now: float) -> dict:
        """Return what the state reports of the commands (Inputs.snapshot's keywords)."""
        return {
            'speed': self.speed.speed,
            'recording': self.routes.recording,
            'site': self.sites.view(),
            'tags': self.tags.view(now),
            'tags_seen': self.tags.seen(now),
            'docking': self.docking.view(now),
            'patrol': self.patrol.view(),
        }

    def charge_refusal(self) -> str | None:
        """Return why driving waits now (the robot's own charge task runs), or None."""
        return charge_refusal(self._inputs.charge)

    def stop_calls_driver(self) -> bool:
        """Return True while estop calls the driver's emergency_stop too (the charge task runs)."""
        return charge_task(self._inputs.charge)

    def tick(self, now: float):
        """Poll the running commands (a poll that raises fails its job), speed and charge state."""
        for entry in list(self._jobs):
            cid, job, poll = entry
            try:
                done = poll(job, now)
            except Exception:
                self._node.log.exception('polling a command failed', id=cid, throttle=5.0)
                if cid is not None:
                    self.finish(cid, False, INTERNAL_ERROR)
                done = True
            if done:
                self._jobs.remove(entry)
        self.speed.tick(now)
        self.charge.tick(now)
        self.patrol.tick(now)

    def running(self, cid: int, job, poll):
        """Answer 'running' and poll job until poll(job, now) returns True."""
        self.ledger.begin(cid)
        self._link.send(self.ledger.answer(cid))
        self._jobs.append((cid, job, poll))

    def unanswered(self, job, poll):
        """Poll job until poll(job, now) returns True, answering nothing: its session ended."""
        self._jobs.append((None, job, poll))

    def finish(self, cid: int, ok: bool, msg: str, data=None):
        """Send and remember the termination of a command."""
        self._link.send(self.ledger.finish(cid, ok, msg, data))

    def chain(
        self, cid: int, steps: list, now: float, data=None, done=None, timeout=None
    ) -> Chain:
        """Run service calls in turn; answer with the last result after done(ok, response)."""
        timeout = self._cfg.commands.call_timeout_sec if timeout is None else timeout

        def poll(job: Chain, at: float) -> bool:
            result = job.poll(at)
            if result is not None:
                ok, message, response = result
                if done is not None:
                    done(ok, response)
                self.finish(cid, ok, message, data if ok else None)
            return result is not None

        job = Chain(self._clients, steps, timeout, now)
        self.running(cid, job, poll)
        return job

    # set_mode -----------------------------------------------------------------------------

    def _set_mode(self, command, now: float):
        target = command.args.get('mode')
        preempt = self._cfg.drive.preempt_sources
        refusal = mode_refusal(target, self._drive.control, self.source, preempt)
        if refusal is not None:
            self.finish(command.id, False, refusal)
            return
        steps = []
        if target == 'remote':  # a patrol continues only after nav_resume
            steps.append(Step(Trigger, 'navigation/pause', Trigger.Request(), required=False))
        else:
            self.zero()
        source = self.source if target == 'remote' else ''
        steps.append(
            Step(SetMode, 'control/set_mode', SetMode.Request(mode=target, source=source))
        )
        self._node.log.info('set_mode', mode=target, id=command.id)
        self.chain(command.id, steps, now, {'mode': target})

    # estop --------------------------------------------------------------------------------

    def _estop(self, command, now: float):
        self._drive.on_estop(now)  # first: sticks go out zero until control/status shows it
        self.patrol.on_estop()  # no next step: the executor's next tick halts the one under way
        if self.stop_calls_driver():  # the ingress leaves such a STOP to the executor
            # the driver forwards nothing while the robot's own charge task drives, zeros neither:
            # its emergency_stop is the one stop that reaches the robot (it ends the task)
            self._node.log.warning(
                "e-stop during the robot's charge task: the driver's emergency_stop too",
                charge=self._inputs.charge,
            )
            self.robot.emergency_stop(command.id, now)
            return
        self.zero()
        self._estop_pub.publish(String(data=self.source))
        self._node.log.error('E-STOP requested by the handheld', id=command.id)
        self.running(command.id, EstopJob(command.id, now), self._poll_estop)

    def estop_alongside(self, cid: int, now: float):
        """Request Dharma's e-stop, unanswered: the driver's emergency_stop answers its command."""
        self._drive.on_estop(now)
        self.patrol.on_estop()
        self.zero()
        self._estop_pub.publish(String(data=self.source))
        self._node.log.error('E-STOP requested with the driver emergency_stop', id=cid)
        self._jobs.append((None, EstopJob(cid, now), self._poll_estop_unanswered))

    def _poll_estop_unanswered(self, job: EstopJob, now: float) -> bool:
        return self._poll_estop(job, now, answer=False)  # its session has ended

    def _poll_estop(self, job: EstopJob, now: float, answer: bool = True) -> bool:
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
        elif step == DONE and answer:
            self.finish(job.cid, True, 'e-stop engaged')
        elif step == FAILED and answer:
            self.finish(job.cid, False, 'e-stop not confirmed by control/status')
        elif step == FAILED:
            self._node.log.error('e-stop not confirmed by control/status', id=job.cid)
        return step in (DONE, FAILED)

    def _estop_release(self, command, now: float):
        control = self._inputs.control  # fresh: checked before every handler but estop
        if not control.estop:
            self._drive.release_estop()  # a STOP that never latched holds the sticks no more
            self.finish(command.id, True, 'e-stop was not engaged')
            return
        refusal = release_refusal(control.estop_reasons, self.source)
        if refusal is not None:
            self.finish(command.id, False, refusal)
            return
        self._node.log.warning('e-stop release requested by the handheld', id=command.id)
        step = Step(Trigger, 'control/estop/release', Trigger.Request())
        self.chain(command.id, [step], now)
