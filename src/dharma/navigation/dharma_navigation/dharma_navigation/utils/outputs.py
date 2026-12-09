"""Everything path_follower_node publishes."""

from __future__ import annotations

import json
import math

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from std_msgs.msg import Header, String
from visualization_msgs.msg import MarkerArray

from dharma_interfaces.msg import NavigationStatus, StopPointEvent
from dharma_navigation.core.config.kinematics import usable_controllers
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.utils import conversions as conv
from dharma_navigation.utils.markers import follower_markers, route_markers
from dharma_utils.ros import COMMAND, EVENTS
from dharma_utils.ros.time import monotonic

STATUS_HOLD_SEC = 1.0
"""After a change of the status or a request, navigation/status goes out every tick this long."""
HEARTBEAT_SEC = 1.0
"""Without a run, a change or a request, the unchanged navigation/status goes out this often."""
CONTROLLER_PERIOD_SEC = 0.2
"""navigation/controller goes out at most this often while only the controller status changes."""
PLAN_PERIOD_SEC = 0.1
"""navigation/controller_plan goes out at most this often while a run drives on a plan."""


class FollowerOutputs:
    """Publishers of the follower: command, status, stop point events and markers."""

    def __init__(self, node):
        self.node = node
        self.cmd = node.create_publisher(Twist, 'control/nav_cmd_vel', COMMAND)
        self.status = node.latched(NavigationStatus, 'navigation/status')
        self.stop_points = node.create_publisher(StopPointEvent, 'navigation/stop_point', EVENTS)
        self.markers = node.create_publisher(MarkerArray, 'navigation/markers', 1)
        self.route = node.latched(MarkerArray, 'navigation/route_markers')
        # the path controllers, the active one and its status (JSON); the poses it plans
        self.controller = node.latched(String, 'navigation/controller')
        self.plan = node.create_publisher(Path, 'navigation/controller_plan', 1)
        self.controllers = usable_controllers()
        self.route_key = None
        self.report = None  # the last report published
        self.held_until = self.sent_at = -math.inf
        self.controller_sent = (None, -math.inf)  # (name, when) of the last controller info
        self.controller_json = ''
        self.plan_sent, self.plan_shown = -math.inf, False

    def hold(self):
        """Publish navigation/status every tick for STATUS_HOLD_SEC (a request was handled)."""
        self.held_until = monotonic() + STATUS_HOLD_SEC

    def header(self) -> Header:
        """Return a header in the map frame, stamped now."""
        stamp = self.node.get_clock().now().to_msg()
        return Header(frame_id=self.node.robot.frames.map, stamp=stamp)

    def command(self, command: Command):
        """Publish a velocity command."""
        self.cmd.publish(conv.twist(command))

    def decision(self, decision, follower, markers: bool):
        """Publish a decision: command, status (every tick in a run), events, markers."""
        if decision.command is not None:
            self.command(decision.command)
        header, now = self.header(), monotonic()
        if decision.report != self.report:
            self.report, self.held_until = decision.report, now + STATUS_HOLD_SEC
        if follower.active or now < self.held_until or now - self.sent_at >= HEARTBEAT_SEC:
            self.status.publish(conv.status_msg(decision.report, header.frame_id, header.stamp))
            self.sent_at = now
        self.events(decision.events)
        self.controller_outputs(follower, header, now)
        if markers:
            if self.markers.get_subscription_count() > 0:  # a drawing per tick for RViz only
                report = decision.report
                drawing = follower_markers(header, report.state, report.message, decision.debug)
                self.markers.publish(drawing)
            self.route_markers(header, follower)

    def events(self, events):
        """Publish stop point events."""
        header = self.header()
        for event in events:
            self.stop_points.publish(conv.stop_event_msg(event, header.frame_id, header.stamp))
            self.node.log.event(
                'stop_point', kind=event.kind.name, index=event.index, detail=event.message
            )

    def route_markers(self, header: Header, follower):
        """Publish the latched route drawing when the route or the next stop changed."""
        stops = follower.stops
        if stops is None:
            return
        key = (id(stops.route), stops.position)
        if key != self.route_key:
            self.route_key = key
            self.route.publish(route_markers(header, stops.route, stops.colors()))

    def controller_outputs(self, follower, header: Header, now: float):
        """Publish the controller info on a change (throttled) and its plan while it drives."""
        controller, name = follower.controller, follower.controller_name
        info = {'controllers': self.controllers, 'controller': name, 'status': controller.status}
        info['path_shift'] = path_shift_info(follower)
        try:
            text = json.dumps(info, allow_nan=False, default=_number)
        except (TypeError, ValueError):  # a status JSON cannot carry: reported as none
            text = json.dumps({**info, 'status': None})
        last_name, last_at = self.controller_sent
        if text != self.controller_json and (
            name != last_name or now - last_at >= CONTROLLER_PERIOD_SEC
        ):
            self.controller.publish(String(data=text))
            self.controller_json, self.controller_sent = text, (name, now)
        plan = controller.planned if follower.active else None
        if plan is not None and len(plan):
            if now - self.plan_sent >= PLAN_PERIOD_SEC:
                self.plan.publish(plan_msg(header, plan))
                self.plan_sent, self.plan_shown = now, True
        elif self.plan_shown:  # an empty path clears it: the run ended or holds on no plan
            self.plan.publish(Path(header=header))
            self.plan_sent, self.plan_shown = now, False


def path_shift_info(follower) -> dict:
    """Return path shift for the app: whether it runs, the offset, its target and limit (m)."""
    # active: it passes obstacles on the loaded route (path_shift with a strafing controller
    # that does not avoid itself); offset: committed, +left, 0 between runs
    tracker = follower.tracker
    if tracker is None or not tracker.shifting:
        return {'active': False, 'offset': 0.0, 'target': 0.0, 'limit': 0.0}
    shift, cfg = tracker.shift, tracker.shift.config
    limit = max(cfg.max_offset, cfg.search_offset) if shift.searching else cfg.max_offset
    running = follower.active
    return {
        'active': True,
        'offset': round(float(shift.offset), 3) if running else 0.0,
        'target': round(float(shift.target), 3) if running else 0.0,
        'limit': round(float(limit), 3),
    }


def _number(value):
    """Return a numpy scalar as a float for JSON (raise TypeError for anything else)."""
    try:
        return float(value)
    except (TypeError, ValueError):
        raise TypeError(f'not JSON: {value!r}') from None


def plan_msg(header: Header, plan) -> Path:
    """Return the (N, 2) map-frame plan as a nav_msgs/Path."""
    msg = Path(header=header)
    for x, y in plan:
        pose = PoseStamped(header=header)
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.w = 1.0
        msg.poses.append(pose)
    return msg
