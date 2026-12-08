"""The ROS side of charging-point docking: what it reads and the navigation calls it makes."""

from __future__ import annotations

from functools import partial

from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger

from dharma_interfaces.msg import LocalizationStatus, NavigationStatus, PlannerStatus, SiteStatus
from dharma_interfaces.srv import GoTo, SetPath
from dharma_navigation.core.docking.point_inputs import (
    WORDS,
    LocView,
    NavView,
    PlannerView,
    PointInputs,
    SiteView,
)
from dharma_navigation.core.docking.state import PoseInput
from dharma_navigation.core.follower.state import FollowerState
from dharma_navigation.core.planning.session import PlannerState
from dharma_navigation.utils import conversions as conv
from dharma_navigation.utils.clients import AsyncCall
from dharma_utils.math import Pose2D
from dharma_utils.robot import Driver
from dharma_utils.ros import LATCHED, SENSOR
from dharma_utils.ros.convert import msg_yaw
from dharma_utils.ros.time import monotonic

CALLS = {
    'go_to': (GoTo, 'planner/go_to'),
    'cancel_plan': (Trigger, 'planner/cancel'),
    'set_path': (SetPath, 'navigation/set_path'),
    'start': (Trigger, 'navigation/start'),
    'stop': (Trigger, 'navigation/stop'),
}


def site_view(msg: SiteStatus) -> SiteView:
    """Return the active site of a site/status, with its charging point when it has one."""
    point = None
    if msg.has_charging_point:
        point = Pose2D(msg.charging_x, msg.charging_y, msg.charging_yaw)
    if point is not None and not point.is_finite():
        point = None
    return SiteView(msg.site, bool(msg.has_map), bool(msg.mapping), point)


def charge_word(msg: String) -> str | None:
    """Return the Driver Contract word of a charge_state (None: not one of its words)."""
    word = msg.data.strip().lower()
    return word if word in WORDS else None


class PointIO:
    """Subscriptions and service clients of charging-point docking in docking_node."""

    def __init__(self, node, state_topic: str, group, clients):
        self.node = node
        self.loc: LocView | None = None
        self.pose: tuple[Pose2D, float] | None = None  # base_link in map, monotonic time
        self.site: SiteView | None = None
        self.nav: tuple[NavigationStatus, float] | None = None
        self.planner: tuple[PlannerStatus, float] | None = None
        self.word: str | None = None
        self.topic = Driver.resolve(node.robot.driver.namespace, state_topic.strip())
        sub = partial(node.create_subscription, callback_group=group)
        sub(LocalizationStatus, 'localization/status', node.locked(self.on_loc), LATCHED)
        sub(PoseWithCovarianceStamped, 'localization/pose', node.locked(self.on_pose), SENSOR)
        sub(SiteStatus, 'site/status', node.locked(self.on_site), LATCHED)
        sub(NavigationStatus, 'navigation/status', node.locked(self.on_nav), LATCHED)
        sub(PlannerStatus, 'planner/status', node.locked(self.on_planner), LATCHED)
        if self.topic:
            sub(String, self.topic, node.locked(self.on_word), LATCHED)
        self.clients = {
            kind: node.create_client(srv, name, callback_group=clients)
            for kind, (srv, name) in CALLS.items()
        }

    # ------------------------------------------------------------------ inputs

    def on_loc(self, msg: LocalizationStatus):
        """Keep whether the robot is localized (LOCALIZED or UNCERTAIN)."""
        localized = msg.state != LocalizationStatus.NONE
        self.loc = LocView(localized, msg.message or ('' if localized else 'none'))

    def on_pose(self, msg: PoseWithCovarianceStamped):
        """Keep base_link in map."""
        p = msg.pose.pose
        self.pose = (Pose2D(p.position.x, p.position.y, msg_yaw(p.orientation)), monotonic())

    def on_site(self, msg: SiteStatus):
        """Keep the active site and its charging point."""
        self.site = site_view(msg)

    def on_nav(self, msg: NavigationStatus):
        """Keep the follower's status (read while going only)."""
        self.nav = (msg, monotonic())

    def on_planner(self, msg: PlannerStatus):
        """Keep the planner's status."""
        self.planner = (msg, monotonic())

    def on_word(self, msg: String):
        """Keep the driver's charge_state (an unknown word: unknown)."""
        word = charge_word(msg)
        if word is None:
            self.node.log.warning('charge_state not in the Driver Contract', word=msg.data)
        self.word = word

    def inputs(self, now: float, control, charging: bool | None, adopt: bool, going: bool):
        """Return one tick's inputs; navigation/status only while going."""
        estop, remote, armed = control
        pose = None if self.pose is None else PoseInput(self.pose[0], now - self.pose[1])
        return PointInputs(
            now, pose, self.loc, estop, remote, armed, charging, self.word, self.site,
            self.nav_view() if going else None, self.planner_view(), adopt,
        )  # fmt: skip

    def nav_view(self) -> NavView | None:
        """Return the last navigation/status (None: none or an unknown state)."""
        if self.nav is None:
            return None
        msg, received = self.nav
        try:
            state = FollowerState(msg.state)
        except ValueError:
            return None
        return NavView(state, int(msg.count), msg.message, tuple(msg.pause_reasons), received)

    def planner_view(self) -> PlannerView | None:
        """Return the last planner/status (None: none or an unknown state)."""
        if self.planner is None:
            return None
        msg, received = self.planner
        try:
            state = PlannerState(msg.state)
        except ValueError:
            return None
        goal = Pose2D(msg.goal_x, msg.goal_y, msg.goal_yaw)
        return PlannerView(state, goal, msg.message, received)

    # ------------------------------------------------------------------ calls

    def call(self, kind: str, payload: tuple, timeout_sec: float, then):
        """Call a navigation service; then(ok, message) once (a timeout is a failure)."""
        srv, _ = CALLS[kind]
        if kind == 'go_to':
            x, y, yaw = (float(v) for v in payload)
            request = GoTo.Request(x=x, y=y, yaw=yaw)
        elif kind == 'set_path':
            request = SetPath.Request(waypoints=conv.waypoints(list(payload)), source='docking')
        else:
            request = srv.Request()
        AsyncCall(self.node, self.clients[kind], request, timeout_sec, then)
