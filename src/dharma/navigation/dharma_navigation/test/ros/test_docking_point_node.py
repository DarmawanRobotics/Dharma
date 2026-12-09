"""docking_node at a charging point: fake navigation, localization, site and a robot program."""

from __future__ import annotations

import math
import threading
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
import rclpy
from rclpy.parameter import Parameter
from ros_rig import call, listen, measured_robot, spin
from std_msgs.msg import String
from std_srvs.srv import Trigger

from dharma_interfaces.msg import (
    DockingStatus,
    LocalizationStatus,
    NavigationStatus,
    SiteStatus,
    SiteTags,
)
from dharma_interfaces.srv import SetPath
from dharma_navigation.docking_node import DockingNode
from dharma_utils.math import Pose2D, quat_from_yaw
from dharma_utils.ros import LATCHED
from dharma_utils.testing import Collector, wait_for

S = DockingStatus
POINT = Pose2D(2.0, 1.0, math.pi / 2.0)
PROGRAMS = {
    'dock': [(0.5, 'docking'), (1.0, 'charging')],
    'undock': [(0.3, 'undocking'), (0.7, 'idle')],
}


class PointWorld:
    """Localization, the site, a follower that drives, and the robot's charging program."""

    def __init__(self, name: str, word: str = 'idle', end_yaw_error: float = 0.0):
        self.node = node = rclpy.create_node(name)
        self.lock = threading.Lock()
        self.pose, self.cmd, self.calls, self.cmds = Pose2D(0.0, 0.0, 0.0), Twist(), [], []
        self.path, self.index, self.state = [], 0, NavigationStatus.INACTIVE
        self.end_yaw_error, self.steps = end_yaw_error, []
        self.pose_pub = node.create_publisher(PoseWithCovarianceStamped, 'localization/pose', 10)
        self.nav_pub = node.create_publisher(NavigationStatus, 'navigation/status', LATCHED)
        self.word_pub = node.create_publisher(String, '/robot/charge_state', LATCHED)
        node.create_publisher(LocalizationStatus, 'localization/status', LATCHED).publish(
            LocalizationStatus(state=LocalizationStatus.LOCALIZED, message='localized')
        )
        site = SiteStatus(site='lobby', has_charging_point=True, charging_x=POINT.x)
        site.charging_y, site.charging_yaw = POINT.y, POINT.yaw
        self.site_pub = node.create_publisher(SiteStatus, 'site/status', LATCHED)
        self.site_pub.publish(site)
        node.create_publisher(SiteTags, 'site/tags', LATCHED).publish(SiteTags(site='lobby'))
        self.word_pub.publish(String(data=word))
        node.create_service(SetPath, 'navigation/set_path', self.on_set_path)
        for name_, handler in (('navigation/start', self.on_start),
                               ('navigation/stop', self.on_stop),
                               ('/robot/dock', self.program('dock')),
                               ('/robot/undock', self.program('undock'))):  # fmt: skip
            node.create_service(Trigger, name_, handler)
        listen(node, Twist, 'control/dock_cmd_vel', self.on_cmd)
        node.create_timer(0.05, self.tick)

    def answer(self, name, response):
        self.calls.append(name)
        response.success, response.message = True, f'{name} ok'
        return response

    def on_set_path(self, request, response):
        with self.lock:
            self.path = [Pose2D(w.x, w.y, w.yaw) for w in request.waypoints]
        return self.answer('set_path', response)

    def on_start(self, request, response):
        with self.lock:
            self.state, self.index = NavigationStatus.FOLLOWING, 0
        return self.answer('start', response)

    def on_stop(self, request, response):
        with self.lock:
            self.state = NavigationStatus.INACTIVE
        return self.answer('stop', response)

    def program(self, name):
        def run(request, response):
            now = time.monotonic()
            with self.lock:
                self.steps = [(now + sum(d for d, _ in PROGRAMS[name][: i + 1]), word)
                              for i, (_, word) in enumerate(PROGRAMS[name])]  # fmt: skip
            return self.answer(name, response)

        return run

    def on_cmd(self, msg: Twist):
        with self.lock:
            self.cmd = msg
            self.cmds.append(time.monotonic())

    def drive(self, dt: float):
        if self.state != NavigationStatus.FOLLOWING or not self.path:
            c = self.cmd if self.cmds and time.monotonic() - self.cmds[-1] < 0.3 else Twist()
            self.pose = self.pose @ Pose2D(c.linear.x * dt, c.linear.y * dt, c.angular.z * dt)
            return
        budget = 1.0 * dt
        while budget > 0.0 and self.index < len(self.path):
            wp, p = self.path[self.index], self.pose
            gap = math.hypot(wp.x - p.x, wp.y - p.y)
            f = 1.0 if gap <= budget else budget / gap
            self.pose = Pose2D(p.x + f * (wp.x - p.x), p.y + f * (wp.y - p.y), wp.yaw)
            budget -= min(gap, budget)
            if f == 1.0:
                self.index += 1
        if self.index >= len(self.path):
            end = self.path[-1]
            self.pose = Pose2D(end.x, end.y, end.yaw + self.end_yaw_error)
            self.state = NavigationStatus.GOAL_REACHED

    def tick(self):
        with self.lock:
            self.drive(0.05)
            while self.steps and self.steps[0][0] <= time.monotonic():
                self.word_pub.publish(String(data=self.steps.pop(0)[1]))
            status = NavigationStatus(state=self.state, count=len(self.path))
            pose = self.pose
        self.nav_pub.publish(status)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id, msg.header.stamp = 'map', self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose.x, pose.y
        q = msg.pose.pose.orientation
        q.x, q.y, q.z, q.w = (float(v) for v in quat_from_yaw(pose.yaw))
        self.pose_pub.publish(msg)


def start(name: str, **world):
    params = [
        Parameter('hooks.start_charge', value=['/robot/dock']),
        Parameter('hooks.stop_charge', value=['/robot/undock']),
        Parameter('charging_point.settle_sec', value=0.6),
    ]
    world = PointWorld(name, **world)
    docking = DockingNode(parameter_overrides=measured_robot() + params)
    status = Collector(world.node, DockingStatus, 'docking/status', LATCHED)
    return docking, world, status, spin(docking, world.node)


def inputs_ready(io, word: str = 'idle') -> bool:
    """True once the site, localization, the pose and the charge word have all arrived."""
    loc = io.loc
    return (io.site is not None and loc is not None and loc.localized
            and io.pose is not None and io.word == word)  # fmt: skip


def stop(docking, world, spinner):
    spinner.stop()
    docking.destroy_node()
    world.node.destroy_node()


def test_goes_aligns_runs_the_program_and_undocks(ros):
    """K2: straight legs, a turn, the robot's program; nothing sent while it runs."""
    docking, world, status, spinner = start('point_world_a', end_yaw_error=0.5)
    try:
        node = world.node
        # the latched inputs arrive in any order: docking/dock checks each of them
        assert wait_for(lambda: inputs_ready(docking.io), 5.0)
        reply = call(spinner, node, Trigger, 'docking/dock')
        assert reply.success and reply.message.startswith('docking started: going'), reply
        # the first docking/status may still be on its way when the call returns
        assert wait_for(
            lambda: status.last is not None and status.last.state == S.PROGRAM, 30.0
        ), status.last
        program = time.monotonic()
        assert wait_for(lambda: status.last.state == S.DOCKED, 20.0), status.last
        last = status.last
        assert last.message == 'docked: charging' and last.charging
        assert (last.mode, last.charge_state, last.header.frame_id) == (
            'charging_point', 'charging', 'map')  # fmt: skip
        assert world.cmds and max(world.cmds) < program  # the turn ended before the program
        assert world.calls == ['set_path', 'start', 'dock']
        assert abs(math.remainder(world.pose.yaw - POINT.yaw, 2 * math.pi)) < math.radians(5.0)
        reply = call(spinner, node, Trigger, 'docking/cancel')
        assert not reply.success and reply.message == 'docked: dock_stop leaves the dock'
        assert call(spinner, node, Trigger, 'docking/undock').success
        assert wait_for(lambda: status.last.state == S.IDLE, 20.0), status.last
        assert status.last.message == 'undocked' and world.calls[-1] == 'undock'
        assert max(world.cmds) < program
    finally:
        stop(docking, world, spinner)


def test_a_charging_robot_is_followed_and_status_stays_quiet(ros):
    """K3: after a restart on the dock: DOCKED at once; idle status only at status_hz."""
    docking, world, status, spinner = start('point_world_b', word='charging')
    try:
        assert wait_for(lambda: status.last is not None and status.last.state == S.DOCKED, 5.0)
        assert status.last.message == 'docked: charging' and status.last.mode == 'charging_point'
        reply = call(spinner, world.node, Trigger, 'docking/dock')
        assert (reply.success, reply.message) == (False, 'docked: dock_stop first')
        count = len(status.messages)
        time.sleep(2.0)
        assert len(status.messages) - count <= 6  # 2 Hz, not the 20 Hz loop
        assert world.cmds == []
    finally:
        stop(docking, world, spinner)


def test_a_robot_on_a_cable_is_not_docked_and_dock_is_refused(ros):
    """line_charging: a Driver Contract word, nothing taken over, dock refused until unplugged."""
    docking, world, status, spinner = start('point_world_c', word='line_charging')
    try:
        assert wait_for(lambda: inputs_ready(docking.io, 'line_charging'), 5.0)
        reply = call(spinner, world.node, Trigger, 'docking/dock')
        cable = 'the robot charges by cable (charge_state line_charging): unplug it first'
        assert (reply.success, reply.message) == (False, cable)
        assert wait_for(lambda: status.last is not None, 3.0)
        assert status.last.state == S.IDLE and not status.last.charging
        assert world.calls == [] and world.cmds == []
    finally:
        stop(docking, world, spinner)
