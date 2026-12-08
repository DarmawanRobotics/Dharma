"""docking_node: dock onto a tag-marked charger, or at the site's charging point (robot's own)."""

from __future__ import annotations

from dataclasses import replace
from functools import partial
import threading
import time

from geometry_msgs.msg import PoseStamped, Twist
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Header
from std_srvs.srv import Trigger

from dharma_interfaces.msg import ControlStatus, DockingStatus, SiteTags
from dharma_navigation.core.config.docking import DockingConfig, renamed_problems
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.docking.control import DockLimits
from dharma_navigation.core.docking.fsm import Docking
from dharma_navigation.core.docking.geometry import field_problems
from dharma_navigation.core.docking.point import PointDocking
from dharma_navigation.core.docking.state import (
    ATTEMPT,
    CHARGING_POINT,
    RESTING,
    TAG,
    D,
    DockInputs,
    PoseInput,
)
from dharma_navigation.utils import conversions as conv
from dharma_navigation.utils import docking as dk
from dharma_navigation.utils.control_check import ControlFieldCheck
from dharma_navigation.utils.docking_services import DockServices
from dharma_navigation.utils.point_io import PointIO
from dharma_utils.config import ConfigError
from dharma_utils.ros import COMMAND, LATCHED, SENSOR, DharmaNode, compat, run_or_exit
from dharma_utils.ros.time import monotonic

SHUTDOWN_ZERO_GAP_SEC = 0.01


class DockingNode(DockServices, DharmaNode):
    """Docking; publishes control/dock_cmd_vel only while it moves the robot itself."""

    def __init__(self, **kwargs):
        super().__init__('docking_node', **kwargs)
        renamed = renamed_problems(compat.parameter_overrides(self))
        if renamed:  # ignored, a legged robot would dock without engaging or charging
            raise ConfigError(renamed)
        self.config = self.declare_config(DockingConfig)
        self.robot = self.declare_robot(measured=True)
        self.lock = threading.RLock()
        cfg = self.config.value
        self.tag = Docking(cfg, self.robot.can_strafe, self.limits())
        self.point = PointDocking(cfg, self.limits())
        self.active, self.mode = self.tag, ''  # the docking docking/status reports
        self.control = (False, False, True)  # estop, remote, armed (no mux heard: armed)
        self.battery: tuple[bool, float] | None = None  # (charging, monotonic time)
        self.site: tuple[str, tuple] | None = None  # site/tags: (site, ((frame, role), ...))
        self.sent: tuple = (None, -1.0)  # (key, monotonic time) of the last docking/status
        group, clients = MutuallyExclusiveCallbackGroup(), ReentrantCallbackGroup()
        self.hooks = dk.DockHooks(self, cfg.hooks, clients)
        self.io = None  # charging point: localization, site, navigation, charge_state
        if cfg.mode != TAG:
            self.io = PointIO(self, cfg.charge.state_topic, group, clients)
        self.cmd_pub = self.create_publisher(Twist, 'control/dock_cmd_vel', COMMAND)
        self.status_pub = self.latched(DockingStatus, 'docking/status')
        self.goal_pub = self.create_publisher(PoseStamped, 'docking/goal', 1)
        sub = partial(self.create_subscription, callback_group=group)
        sub(ControlStatus, 'control/status', self.locked(self.on_control), LATCHED)
        sub(BatteryState, 'battery', self.locked(self.on_battery), SENSOR)
        sub(SiteTags, 'site/tags', self.locked(self.on_site_tags), LATCHED)
        for name, handler in (('dock', self.on_dock), ('undock', self.on_undock),
                              ('cancel', self.on_cancel)):  # fmt: skip
            self.create_service(Trigger, f'docking/{name}', self.locked(handler),
                                callback_group=group)  # fmt: skip
        self.config.on_change(lambda old, new: self.locked(self.on_config)(new))
        self.robot.on_change(lambda old, new: self.locked(self.on_robot)())
        if cfg.mode != CHARGING_POINT:  # the field is checked against the tag's docked pose
            self.field_check = ControlFieldCheck(
                self, cfg.control_node, self.check_field,
                'docking goal inside the control field', 'docking goal clear of the control field',
            )  # fmt: skip
        self.add_shutdown_hook(self.on_shutdown)
        period = 1.0 / cfg.control_rate
        self.every(period, self.locked(self.on_tick), group=group, on_error=self.fail)
        self.log.info('docking ready', goal=cfg.goal.distance, mode=cfg.mode)

    def locked(self, fn):
        """Return fn running under the state lock."""

        def run_locked(*args):
            with self.lock:
                return fn(*args)

        return run_locked

    def limits(self) -> DockLimits:
        """Return the speed caps of the robot profile."""
        limits, strafe = self.robot.limits, self.robot.can_strafe
        return DockLimits(limits.max_vx, limits.max_vy if strafe else 0.0, limits.max_wz)

    def check_field(self, lateral_margin, human_speed, margin, turn_margin=None) -> list:
        """Return why the mux field (its values) would hold the robot short of the dock."""
        cfg = self.config
        speed = cfg.approach.min_speed
        return field_problems(cfg.goal, self.robot.value, speed, margin, human_speed)

    def driving(self) -> bool:
        """Return True while a docking moves the robot itself (control/dock_cmd_vel)."""
        tag = self.tag
        return tag.state in ATTEMPT or tag.step == 'reverse' or self.point.driving()

    # ------------------------------------------------------------------ inputs

    def pose_input(self) -> PoseInput | None:
        """Return base_link in odom from TF with its age."""
        frames = self.robot.frames
        result = self.tf.lookup(frames.odom, frames.base)
        return None if result is None else PoseInput(result.pose2d, result.age)

    def charging(self, now: float) -> bool | None:
        """Return whether a fresh battery state reports charging (None: none)."""
        if self.battery is None:
            return None
        fresh = now - self.battery[1] <= self.config.charge.battery_timeout_sec
        return self.battery[0] if fresh else None

    def inputs(self, now: float) -> DockInputs:
        """Collect the tag docking's inputs; TF is read unless it is idle."""
        estop, remote, armed = self.control
        if self.tag.state is D.IDLE:  # FAILED still reports the tag (what went wrong)
            return DockInputs(now, None, None, estop, remote, armed, self.charging(now))
        pose = self.pose_input()
        frame, axis = self.tag.frame, self.config.tag.normal_axis
        tag = dk.tag_input(self.tf, self.robot.frames.odom, frame, pose, axis) if frame else None
        return DockInputs(now, pose, tag, estop, remote, armed, self.charging(now))

    def point_inputs(self, now: float):
        """Collect the charging-point docking's inputs."""
        adopt = self.tag.state in RESTING
        going = self.point.state is D.GOING
        return self.io.inputs(now, self.control, self.charging(now), adopt, going)

    def on_control(self, msg: ControlStatus):
        """Keep the e-stop, REMOTE mode and whether navigation is armed."""
        self.control = (bool(msg.estop), msg.mode == ControlStatus.MODE_REMOTE, bool(msg.armed))

    def on_site_tags(self, msg: SiteTags):
        """Keep the active site's tags; an attempt in progress keeps the frame it started with."""
        self.site = (msg.site, tuple((t.frame, t.role) for t in msg.tags))

    def on_battery(self, msg: BatteryState):
        """Keep whether the battery charges."""
        self.battery = (dk.is_charging(msg), monotonic())

    # ------------------------------------------------------------------ the loop

    def on_tick(self):
        """Run one tick of both dockings and publish what they decided."""
        now = monotonic()
        decisions = [(self.tag, self.tag.tick(self.inputs(now)))]
        if self.io is not None:
            decision = self.point.tick(self.point_inputs(now))
            if decision.changed and not self.point.resting() and self.active is not self.point:
                self.active, self.mode = self.point, CHARGING_POINT  # the robot's own program
            decisions.append((self.point, decision))
        for fsm, decision in decisions:
            self.apply(fsm, decision)
        report = next(d.report for fsm, d in decisions if fsm is self.active)
        self.publish_status(report, now)

    def apply(self, fsm, decision):
        """Publish one docking's command and goal, log its notes, make its calls."""
        if decision.command is not None:
            self.cmd_pub.publish(conv.twist(decision.command))
        state, point = decision.report.state, fsm is self.point
        if decision.goal is not None and (decision.changed if point else state in ATTEMPT):
            header = self.header(point)
            self.goal_pub.publish(dk.goal_msg(decision.goal, header.frame_id, header.stamp))
        for note in decision.notes:
            mode = CHARGING_POINT if point else TAG
            self.log.event('docking', state=state.name, mode=mode, detail=note)
        if state is D.FAILED and decision.changed:
            self.log.error('docking failed', reason=decision.report.message)
        if decision.hooks is not None:
            self.run_hooks(fsm, decision.hooks)
        for call in decision.calls:
            timeout = self.config.charging_point.call_timeout_sec
            self.io.call(call.kind, call.payload, timeout, self.call_done(call))

    def publish_status(self, report, now: float):
        """Publish docking/status: every tick while driving, else on change and at status_hz."""
        word = self.io.word if self.io is not None else None
        report = replace(report, mode=self.mode, charge_state=word or '')
        message = '' if report.state is D.GOING else report.message  # its distance moves
        key = (report.state, report.mode, report.charge_state, report.charging,
               report.pause_reasons, message)  # fmt: skip
        last, at = self.sent
        if not self.driving() and key == last and now - at < 1.0 / self.config.status_hz:
            return
        self.sent = (key, now)
        header = self.header(self.active is self.point)
        self.status_pub.publish(dk.status_msg(report, header.frame_id, header.stamp))

    def run_hooks(self, fsm, request):
        """Call a hook group; its answer goes back to the docking that asked, under the lock."""

        def then(ok, message):
            with self.lock:
                taken = fsm.on_hooks(request.ticket, ok, message)
            self.log.info('docking hooks', group=request.group, ok=ok, detail=message,
                          taken=taken)  # fmt: skip

        self.hooks.call(request.group, then)

    def call_done(self, call):
        """Return the answer handler of a navigation call of the charging-point docking."""

        def then(ok, message):
            with self.lock:
                taken = self.point.on_call(call.ticket, ok, message, monotonic())
            level = self.log.info if ok else self.log.warning
            level('docking navigation call', call=call.kind, ok=ok, detail=message, taken=taken)

        return then

    def header(self, point: bool) -> Header:
        """Return a header in the odom frame (charging point: map), stamped now."""
        frames = self.robot.frames
        frame = frames.map if point else frames.odom
        return Header(frame_id=frame, stamp=self.get_clock().now().to_msg())

    def on_config(self, config):
        """Apply new parameters to both dockings."""
        self.tag.configure(config)
        self.point.configure(config)

    def on_robot(self):
        """Apply a new robot profile; a docking that moves the robot stops (one zero)."""
        moving = self.driving()
        if moving:
            self.active.cancel('robot profile changed')
            self.cmd_pub.publish(conv.twist(Command()))
        self.tag.can_strafe = self.robot.can_strafe
        self.tag.limits = self.point.limits = self.limits()
        self.tag.configure(self.config.value)
        self.log.warning('robot profile changed' + (': docking stopped' if moving else ''))

    def fail(self, error: Exception):
        """Stop (one zero if it moved the robot) and log it when a tick raised."""
        self.log.exception('docking tick failed, docking stopped', error=str(error))
        with self.lock:
            moving = self.driving()
            if self.active is self.tag or self.tag.state not in RESTING:
                self.tag.cancel(f'internal error: {error}')
            if self.io is not None and (self.active is self.point or not self.point.resting()):
                self.point.internal_error(str(error))
            if moving:
                self.cmd_pub.publish(conv.twist(Command()))

    def on_shutdown(self):
        """Leave a moving robot with a zero command (run() stopped the tick before)."""
        if self.driving():
            for _ in range(3):
                self.cmd_pub.publish(conv.twist(Command()))
                time.sleep(SHUTDOWN_ZERO_GAP_SEC)  # depth-1 COMMAND QoS: Foxy drops bursts


def main(args=None):
    """Run the node (a second thread serves the hook and navigation clients)."""
    run_or_exit(DockingNode, threads=2, args=args)


if __name__ == '__main__':
    main()
