"""path_follower_node: the ROS side of core.follower.Follower."""

from __future__ import annotations

from functools import partial
import threading

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Trigger

from dharma_interfaces.msg import (
    AvoidanceCommand,
    ControlStatus,
    LocalizationStatus,
    SectorScan,
    WaypointPath,
)
from dharma_interfaces.srv import SetPath
from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.controllers import Command
from dharma_navigation.core.follower.state import Inputs, PoseInput, ScanInput
from dharma_navigation.core.path.processing import process
from dharma_navigation.core.path.route import Route
from dharma_navigation.utils import conversions as conv
from dharma_navigation.utils.control_check import ControlFieldCheck
from dharma_navigation.utils.hooks import FollowerHooks
from dharma_navigation.utils.kinematics import Kinematics
from dharma_navigation.utils.known_free import UnseenInput
from dharma_navigation.utils.outputs import FollowerOutputs
from dharma_navigation.utils.pose_source import PoseSource
from dharma_navigation.utils.pose_wait import wait_for_pose
from dharma_utils.ros import COMMAND, LATCHED, SENSOR, DharmaNode, compat, run_or_exit
from dharma_utils.ros.qos import SENSOR_LATEST
from dharma_utils.ros.time import monotonic


class PathFollowerNode(DharmaNode):
    """Follow routes and planned paths; publishes control/nav_cmd_vel."""

    def __init__(self, **kwargs):
        super().__init__('path_follower_node', **kwargs)
        self.config = self.declare_config(FollowerConfig)
        self.robot = self.declare_robot(measured=True)
        self.lock = threading.RLock()
        self.kinematics = Kinematics(self)  # declares <controller>.* and <avoidance mode>.*
        self.follower = self.kinematics.follower()
        self.scan, self.avoidance = None, None
        self.waypoints_stamp, self.last_tick, self.battery_warned = None, None, False
        self.state_group = MutuallyExclusiveCallbackGroup()
        self.hooks = FollowerHooks(self, self.config.hooks, ReentrantCallbackGroup(), self.lock)
        self.out = FollowerOutputs(self)
        config = self.config.value  # the margins are read-only
        self.field_check = ControlFieldCheck(self, self.config.control_node, config.check_control)
        self.subscriptions_and_services()
        self.config.on_change(self.on_config)
        self.robot.on_change(lambda old, new: self.locked(self.on_robot)())
        for name, cfg in self.kinematics.controllers.items():
            cfg.on_change(lambda old, new, name=name: self.locked(self.on_controller_config)(name))
        for name, cfg in self.kinematics.modes.items():
            cfg.on_change(lambda old, new, name=name: self.locked(self.on_mode_config)(name, new))
        self.add_shutdown_hook(self.on_shutdown)
        period = 1.0 / self.config.control_rate
        self.every(period, self.locked(self.on_tick), group=self.state_group, on_error=self.fail)

    def subscriptions_and_services(self):
        """Wire every input and service into the state group (DharmaNode: no QoS events)."""
        group = self.state_group
        sub = partial(self.create_subscription, callback_group=group)
        held = partial(self.locked, request=True)  # a request: navigation/status goes out at once
        sub(WaypointPath, 'navigation/waypoints', held(self.on_waypoints), LATCHED)
        sub(SectorScan, 'perception/safety_scan', self.on_scan, SENSOR_LATEST)
        sub(AvoidanceCommand, 'navigation/avoidance', self.on_avoidance, COMMAND)
        sub(ControlStatus, 'control/status', self.locked(self.on_control), LATCHED)
        sub(LocalizationStatus, 'localization/status', self.locked(self.on_localization), LATCHED)
        sub(BatteryState, 'battery', self.locked(self.on_battery), SENSOR)
        self.pose_source = PoseSource(self, group, self.lock)  # TF and odom, released when idle
        self.unseen = UnseenInput(self, group, self.config.value.known_free, self.robot.value)
        srv = self.create_service
        srv(SetPath, 'navigation/set_path', held(self.on_set_path), callback_group=group)
        for name, handler in (('stop', self.on_stop), ('pause', self.on_pause),
                              ('resume', self.on_resume)):  # fmt: skip
            srv(Trigger, f'navigation/{name}', held(handler), callback_group=group)
        # start waits for the pose outside the state group: the tick and the inputs keep running
        srv(Trigger, 'navigation/start', self.on_start,
            callback_group=MutuallyExclusiveCallbackGroup())  # fmt: skip

    def locked(self, fn, request: bool = False):
        """Return fn running under the state lock (request: navigation/status goes out at once)."""

        def run_locked(*args):
            with self.lock:
                if request:
                    self.out.hold()
                return fn(*args)

        return run_locked

    def make_controller(self, name: str | None = None):
        """Build the path controller (default: the one for this robot) with its limits."""
        return self.kinematics.controller(name)

    def pose_input(self) -> PoseInput | None:
        """Return the robot pose from TF with its age (frames from robot.frames)."""
        return self.pose_source.pose()

    def on_tick(self):
        """Run one control tick and publish what it decided."""
        now = monotonic()
        dt = 1.0 / self.config.control_rate if self.last_tick is None else now - self.last_tick
        self.last_tick = now
        scan, avoidance, age = None, None, float('inf')
        if self.scan is not None:
            view, blocked, at = self.scan
            scan = ScanInput.of(view, blocked, now - at, self.unseen.space())
        if self.avoidance is not None:
            avoidance, at = self.avoidance
            age = now - at
        twist = self.pose_source.measured_twist(now) or self.follower.shaper.last
        dt = min(max(dt, 0.0), 0.5)
        pose = self.pose_input() if self.follower.active else None  # tick reads it in a run only
        inputs = Inputs(now, dt, pose, scan, avoidance, age, twist)
        self.publish(self.follower.tick(inputs))
        self.pose_source.release_if_idle(now, self.follower.active or self.hooks.has_start)

    def publish(self, decision):
        """Publish a decision and start the inspections it asks for."""
        self.out.decision(decision, self.follower, self.config.markers)
        if decision.inspect is not None:
            self.hooks.run_inspection(self.follower, decision.inspect[1], self.out.events)

    def take_route(self, points, source: str) -> tuple[bool, str]:
        """Give the follower a route; a running follower starts over on it."""
        try:
            route = Route.from_points(points)
        except ValueError as error:
            return False, f'route from {source} refused: {error}'
        self.pose_source.want()  # a start comes next, mostly
        pose = self.pose_input() if self.follower.active else None  # set_route reads it then only
        ok, message = self.follower.set_route(route, pose.pose if pose else None)
        self.out.route_key = None
        self.log.info('route', source=source, points=len(route), ok=ok, detail=message)
        if not ok:
            self.zero()
        return ok, message

    def on_waypoints(self, msg: WaypointPath):
        """Take a route published by path_loader_node; a redelivery (same stamp) is ignored."""
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp == self.waypoints_stamp:
            return
        self.waypoints_stamp = stamp
        try:
            self.take_route(conv.route_points(msg.waypoints), 'navigation/waypoints')
        except ValueError as error:
            self.log.error('route refused', error=str(error))

    def on_set_path(self, request, response):
        """Service: take a path (the planner); process it like a route when asked."""
        try:
            points = conv.route_points(request.waypoints)
        except ValueError as error:
            response.success, response.message = False, str(error)
            return response
        if request.process and len(points) >= 3:
            points, _ = process(points, self.config.processing)
        source = request.source.strip() or 'navigation/set_path'
        response.success, response.message = self.take_route(points, source)
        return response

    def on_start(self, request, response):
        """Service: start (after the start hooks, asynchronously) from where the robot is."""
        # outside the state lock: the tick, TF and the other services run meanwhile
        self.pose_source.want()
        pose = wait_for_pose(self, self.pose_input, self.config.pose_wait_sec)
        with self.lock:
            return self.start_locked(pose, response)

    def start_locked(self, pose, response):
        """Start with the pose found (under the state lock)."""
        self.out.hold()
        if not self.hooks.has_start:
            response.success, response.message = self.follower.start(pose.pose if pose else None)
            return response
        response.success, response.message = True, 'starting: waiting for the start hooks'

        def then(ok, message):
            if not ok:
                self.log.error('start hooks failed, not starting', detail=message)
                return
            self.pose_source.want()
            now = self.pose_input()
            started, note = self.follower.start(now.pose if now else None)
            self.log.info('started' if started else 'start refused', detail=note)

        self.hooks.run_start(then)
        return response

    def on_stop(self, request, response):
        """Service: stop navigation (one zero now)."""
        self.hooks.cancel_start()
        self.out.command(self.follower.stop('stopped by navigation/stop'))
        self.hooks.run_stop()
        response.success, response.message = True, 'stopped'
        return response

    def on_pause(self, request, response):
        """Service: hold position, keep the progress."""
        self.follower.pause()
        self.zero()
        response.success, response.message = True, 'paused'
        return response

    def on_resume(self, request, response):
        """Service: clear the operator pause and a released e-stop."""
        response.success, response.message = self.follower.resume()
        return response

    def on_scan(self, msg: SectorScan):
        """Keep the safety scan; a sector without data is an obstacle, none with data blocks."""
        robot, reach = self.robot, self.follower.guard.reach()
        view, blocked = conv.scan_view(msg, robot.footprint, reach, robot.frames.base)
        self.scan = (view, blocked, monotonic())
        self.unseen.on_scan(msg)

    def on_avoidance(self, msg: AvoidanceCommand):
        """Keep the latest avoidance output."""
        self.avoidance = (conv.avoidance_out(msg), monotonic())

    def on_control(self, msg: ControlStatus):
        """Pause reasons from the control mux: estop (sticky), remote mode, not armed."""
        remote = msg.mode == ControlStatus.MODE_REMOTE
        self.follower.on_control(bool(msg.estop), remote, bool(msg.armed))

    def on_localization(self, msg: LocalizationStatus):
        """Pause while not localized."""
        self.follower.on_localization(msg.state != LocalizationStatus.NONE)

    def on_battery(self, msg: BatteryState):
        """Low battery: no new lap; critical: pause; outside 0..1 (battery_scale): warn once."""
        problem = self.follower.on_battery(float(msg.percentage))
        if problem and not self.battery_warned:
            self.battery_warned = True
            topic = compat.resolve_topic_name(self, 'battery')
            self.log.warning(f'battery {problem}', topic=topic)

    def on_config(self, old, new):
        """Apply new parameters (under the state lock)."""
        with self.lock:
            resolved = self.kinematics.config(new)
            self.follower.configure(resolved)
            self.hooks.config = new.hooks
            name = resolved.controller
            if name != self.follower.controller_name:
                self.kinematics.switch(self.follower, name)
            self.log.info('parameters applied', controller=self.follower.controller_name)

    def on_controller_config(self, name: str):
        """Rebuild the controller whose parameters changed."""
        if name == self.follower.controller_name:
            self.follower.set_controller(name, self.make_controller(name))

    def on_mode_config(self, name: str, config):
        """Give the follower the new parameters of an avoidance mode."""
        self.follower.set_mode_config(name, config)

    def on_robot(self):
        """Stop and rebuild the follower on the same route for a new robot profile."""
        route = self.follower.tracker.route if self.follower.tracker else None
        self.zero()
        self.follower.stop('robot profile changed')
        self.follower = self.kinematics.follower()
        if route is not None:
            self.follower.set_route(route)
        self.log.warning('robot profile changed: navigation stopped')

    def zero(self):
        """Publish one zero command."""
        self.out.command(self.follower.shaper.stop())

    def fail(self, error: Exception):
        """Stop (zero) and log it when a control tick raised."""
        self.log.exception('control tick failed, navigation stopped', error=str(error))
        with self.lock:
            self.out.command(self.follower.stop(f'internal error: {error}'))

    def on_shutdown(self):
        """Leave the robot with a zero command."""
        for _ in range(3):
            self.out.command(Command())


def main(args=None):
    """Run the node (a second thread serves the hook clients)."""
    run_or_exit(PathFollowerNode, threads=2, args=args)


if __name__ == '__main__':
    main()
