"""planner_node: plan on the site map to a pose, hand the path to the follower, replan."""

from __future__ import annotations

import math

from nav_msgs.msg import OccupancyGrid, Path
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from std_srvs.srv import Trigger

from dharma_interfaces.msg import NavigationStatus, PlannerStatus, SectorScan
from dharma_interfaces.srv import GoTo, PlanPath, SetPath
from dharma_navigation.core.config.planner import PlannerConfig
from dharma_navigation.core.follower.state import FollowerState
from dharma_navigation.core.planning.blind import starts_unseen
from dharma_navigation.core.planning.costmap import build_costmap
from dharma_navigation.core.planning.footprint import FootprintChecker
from dharma_navigation.core.planning.planner import Plan, Planner
from dharma_navigation.core.planning.session import Action, GoalSession, PlannerState
from dharma_navigation.utils import conversions as conv
from dharma_navigation.utils.clients import AsyncCall, call_and_wait
from dharma_navigation.utils.goal_inputs import GoalInputs
from dharma_navigation.utils.pose_wait import wait_for_pose
from dharma_utils.math import Pose2D
from dharma_utils.ros import LATCHED, DharmaNode, run_or_exit
from dharma_utils.ros.time import monotonic
from dharma_utils.safety import stopping_distance


class PlannerNode(DharmaNode):
    """planner/go_to, planner/plan and planner/cancel on the map topic."""

    def __init__(self, **kwargs):
        super().__init__('planner_node', **kwargs)
        self.config = self.declare_config(PlannerConfig)
        self.robot = self.declare_robot()
        self.grid, self.costmap, self.scan, self.nav = None, None, None, None
        self.session = GoalSession(self.config.monitor)
        self.config.on_change(self.on_config)
        self.robot.on_change(lambda old, new: self.invalidate())
        work, cancel, clients = (
            MutuallyExclusiveCallbackGroup(),
            MutuallyExclusiveCallbackGroup(),
            ReentrantCallbackGroup(),
        )
        self.path_pub = self.latched(Path, 'planner/path')
        self.status_pub = self.latched(PlannerStatus, 'planner/status')
        self.costmap_pub = self.latched(OccupancyGrid, 'planner/costmap')
        self.set_path = self.create_client(SetPath, 'navigation/set_path', callback_group=clients)
        self.start = self.create_client(Trigger, 'navigation/start', callback_group=clients)
        self.stop = self.create_client(Trigger, 'navigation/stop', callback_group=clients)
        # One exclusive group per input; DharmaNode adds no QoS event handlers, which busy-wake the
        # multi-threaded executor on Jazzy once a publisher is matched, delaying TF and services.
        for msg_type, topic, callback, qos in (
            (OccupancyGrid, 'map', self.on_map, LATCHED),
            (NavigationStatus, 'navigation/status', self.on_nav, LATCHED),
        ):
            self.create_subscription(
                msg_type,
                topic,
                callback,
                qos,
                callback_group=MutuallyExclusiveCallbackGroup(),
            )
        self.create_service(PlanPath, 'planner/plan', self.on_plan, callback_group=work)
        self.create_service(GoTo, 'planner/go_to', self.on_go_to, callback_group=work)
        self.create_service(Trigger, 'planner/cancel', self.on_cancel, callback_group=cancel)
        monitor = self.every(0.1, self.monitor, group=work)
        self.goal_inputs = GoalInputs(self, self.on_scan, monitor)  # the scan and TF when needed
        self.every(1.0 / self.config.status_hz, self.on_status_timer, group=cancel)
        self.publish_status()

    def on_map(self, msg: OccupancyGrid):
        """Keep the map; the costmap is rebuilt on the next plan."""
        try:
            self.grid = conv.map_grid(msg)
        except ValueError as error:
            self.grid = None
            self.log.error('map not usable', error=str(error))
        self.invalidate()

    def on_nav(self, msg: NavigationStatus):
        """Keep the follower state."""
        try:
            self.nav = (FollowerState(msg.state), monotonic())
        except ValueError:
            self.nav = None

    def on_scan(self, msg: SectorScan):
        """Keep the safety scan obstacles and where it has no data; none with data is blind."""
        reach = self.start_length() + self.robot.footprint.circumscribed_radius
        view, blind = conv.scan_view(msg, self.robot.footprint, reach, self.robot.frames.base)
        self.scan = (view.points, view.unseen, blind, monotonic())

    def start_length(self) -> float:
        """Return the stopping distance at full speed: the start of a path that must be seen."""
        lim = self.robot.limits
        speed = math.hypot(lim.max_vx, lim.max_vy)
        return stopping_distance(speed, lim.max_decel, lim.reaction_time)

    def on_config(self, old, new):
        """Rebuild the costmap with the new parameters."""
        self.session.config = new.monitor
        self.invalidate()

    def invalidate(self):
        """Forget the cached costmap."""
        self.costmap = None

    def robot_pose(self) -> Pose2D | None:
        """Return the robot pose in the map, None when unknown or older than tf_timeout_sec."""
        self.goal_inputs.pose_wanted()
        frames = self.robot.frames
        result = self.tf.fresh(frames.map, frames.base, self.config.tf_timeout_sec)
        return None if result is None else result.pose2d

    def live_obstacles(self, pose: Pose2D):
        """Return (obstacles in the map, unseen points (robot frame), error) or a problem."""
        if not self.config.use_live_obstacles:
            return None, None, ''
        if self.scan is None or monotonic() - self.scan[3] > self.config.scan_timeout_sec:
            return None, None, 'no fresh safety scan to replan with'
        points, unseen, blind, _ = self.scan
        if blind:
            return None, None, 'the safety scan is blind (no sector has data)'
        return pose.apply(points), unseen, ''

    def plan(self, goal: Pose2D, live: bool, wait: bool = False, give_up=None) -> Plan:
        """Plan from the robot to goal (wait: up to pose_wait_sec for the robot pose)."""
        pose = (
            wait_for_pose(self, self.robot_pose, self.config.pose_wait_sec, give_up)
            if wait
            else self.robot_pose()
        )
        if pose is None:
            frames = self.robot.frames
            within = f' within {self.config.pose_wait_sec:g} s' if wait else ''
            return Plan(
                False, f'robot pose unknown (no fresh {frames.map} -> {frames.base}{within})'
            )
        if self.grid is None:
            return Plan(False, 'no map: load a site with a map first')
        extra, unseen, error = self.live_obstacles(pose) if live else (None, None, '')
        if error:
            return Plan(False, error)
        cfg, footprint = self.config.value, self.robot.footprint
        costmap = self.costmap
        if costmap is None or extra is not None:
            costmap = build_costmap(self.grid, footprint, cfg.costmap, extra)
            if extra is None:
                self.costmap = costmap
            if cfg.publish_costmap:
                stamp = self.get_clock().now().to_msg()
                self.costmap_pub.publish(conv.costmap_msg(costmap, self.robot.frames.map, stamp))
        checker = FootprintChecker(costmap, footprint, cfg.costmap.margin)
        plan = Planner(costmap, checker, cfg.search).plan(pose, goal)
        margin = cfg.blind.turn_margin_m
        check = (footprint, pose, plan.waypoints, unseen, self.start_length(), margin)
        if plan.ok and unseen is not None and starts_unseen(*check):
            return Plan(False, 'the path starts toward sectors without data (blind)')
        return plan

    def send(self, plan: Plan) -> tuple[bool, str]:
        """Load the plan into the follower and start it; checks the cancel flag in between."""
        timeout = self.config.service_timeout_sec
        request = SetPath.Request(waypoints=conv.waypoints(plan.waypoints), source='planner')
        for client, req in ((self.set_path, request), (self.start, Trigger.Request())):
            if self.session.cancel_requested:
                return False, 'cancelled'
            result, error = call_and_wait(client, req, timeout)
            if result is None or not result.success:
                return False, f'{client.srv_name}: {error or result.message}'
        stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(conv.nav_path(plan.waypoints, self.robot.frames.map, stamp))
        return True, ''

    def stop_navigation(self):
        """Stop the follower (asynchronously, the outcome logged)."""

        def done(ok, message):
            if not ok:
                self.log.warning('could not stop navigation', detail=message)

        AsyncCall(self, self.stop, Trigger.Request(), self.config.service_timeout_sec, done)

    def session_cancelled(self) -> bool:
        """Return True when planner/cancel was called for the current goal."""
        return self.session.cancel_requested

    def walk(self, live: bool, reason: str = '', wait: bool = False) -> bool:
        """Plan to the session goal and send it; on failure end the goal and stop."""
        with self.goal_inputs.planning():
            plan = self.plan(self.session.goal, live, wait, self.session_cancelled)
        if self.session.cancel_requested:
            return False
        if not plan.ok:
            self.fail(plan.message if not reason else f'{reason}, {plan.message}')
            return False
        ok, error = self.send(plan)
        if self.session.cancel_requested:
            self.stop_navigation()
            return False
        if not ok:
            self.fail(error)
            return False
        self.session.following(plan, monotonic(), f'replanned, {plan.message}' if reason else '')
        self.publish_status()
        return True

    def fail(self, reason: str):
        """End the goal as failed; the follower is stopped whatever it got."""
        if self.session.cancel_requested:
            return
        self.session.end(PlannerState.FAILED, reason)
        self.log.error('goal failed', detail=self.session.message)
        self.stop_navigation()
        self.publish_status()

    def on_plan(self, request, response):
        """Service: plan to a pose without moving."""
        goal = Pose2D(request.x, request.y, request.yaw)
        if not goal.is_finite():
            response.success, response.message = False, 'goal x, y and yaw must be finite'
            return response
        with self.goal_inputs.planning():
            plan = self.plan(goal, live=False, wait=True)
        response.success, response.message = plan.ok, plan.message
        response.waypoints, response.length = conv.waypoints(plan.waypoints), float(plan.length)
        return response

    def on_go_to(self, request, response):
        """Service: plan to a pose, load the path into the follower and start it."""
        goal = Pose2D(request.x, request.y, request.yaw)
        if not goal.is_finite():
            response.success, response.message = False, 'goal x, y and yaw must be finite'
            return response
        self.goal_inputs.begin(self.session, goal)  # the scan and the monitor for this goal
        self.publish_status()
        response.success = self.walk(live=False, wait=True)
        response.message = self.session.message
        return response

    def on_cancel(self, request, response):
        """Service: stop walking (never waits for a plan in progress)."""
        was = self.session.state
        self.session.cancel_requested = True
        self.stop_navigation()
        if self.session.active:
            self.session.end(PlannerState.CANCELLED, 'cancelled')
            self.publish_status()
        response.success, response.message = True, f'stopped ({was.name.lower()})'
        return response

    def monitor(self):
        """Follow the follower: arrival, blockage, failure, being stopped."""
        if self.session.state is not PlannerState.FOLLOWING:
            if not self.session.active:
                self.goal_inputs.monitor.cancel()  # until the next goal begins
            return
        nav, received = self.nav or (None, -math.inf)
        step = self.session.monitor(nav, received, monotonic(), self.robot_pose())
        if step.action is Action.STOP:
            self.stop_navigation()
        elif step.action is Action.REPLAN:
            self.session.replanning(step.reason)
            self.publish_status()
            self.walk(live=True, reason=step.reason, wait=True)
        if self.session.state is not PlannerState.FOLLOWING:
            self.log.info('goal ended', state=self.session.state.name, detail=self.session.message)
            self.publish_status()

    def publish_status(self):
        """Publish planner/status (latched)."""
        session = self.session
        msg = PlannerStatus(state=session.state.value, message=session.message)
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.robot.frames.map
        if session.goal is not None:
            msg.goal_x, msg.goal_y, msg.goal_yaw = session.goal.x, session.goal.y, session.goal.yaw
        msg.path_length = float(session.plan.length) if session.plan else 0.0
        pose = self.robot_pose() if session.active else None  # remaining() ignores it then
        msg.remaining = float(session.remaining(pose))
        msg.replans = session.replans
        self.status_pub.publish(msg)

    def on_status_timer(self):
        """Publish planner/status; drop the scan and TF IDLE_SEC after the last goal."""
        self.publish_status()
        self.goal_inputs.tidy(self.session.active)


def main(args=None):
    """Run the node (planning, cancel and service clients on separate threads)."""
    run_or_exit(PlannerNode, threads=4, args=args)


if __name__ == '__main__':
    main()
