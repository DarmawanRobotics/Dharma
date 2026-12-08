"""planner_node in-process against a fake follower on a room with a door."""

from __future__ import annotations

import math
import time

from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.parameter import Parameter
from ros_rig import World, call, ready_handler, spin, take_as_foxy_and_humble
from std_srvs.srv import Trigger

from dharma_interfaces.msg import NavigationStatus, PlannerStatus
from dharma_interfaces.srv import GoTo, PlanPath, SetPath
from dharma_navigation import planner_node
from dharma_navigation.planner_node import PlannerNode
from dharma_navigation.utils import goal_inputs
from dharma_utils.ros import LATCHED, compat
from dharma_utils.ros.time import monotonic
from dharma_utils.testing import Collector, Spinner, wait_for

P = PlannerStatus
INACTIVE = NavigationStatus.INACTIVE


def room_map() -> OccupancyGrid:
    """A 10 x 6 m room: a wall at x = 5 with a 1.2 m door at y = 0.5 .. 1.7."""
    data = np.zeros((120, 200), dtype=np.int8)
    data[0, :] = data[-1, :] = 100
    data[:, 0] = data[:, -1] = 100
    data[:, 100] = 100
    data[10:34, 100] = 0
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.resolution = 0.05
    msg.info.width, msg.info.height = 200, 120
    msg.info.origin.orientation.w = 1.0
    msg.data = data.ravel().tolist()
    return msg


class FakeFollower:
    """navigation/set_path, start, stop and a navigation/status the test steers."""

    def __init__(self, node, delay=0.0):
        self.node, self.delay = node, delay
        self.paths, self.calls = [], []
        self.state = NavigationStatus.INACTIVE
        group = ReentrantCallbackGroup()
        self.status = node.create_publisher(NavigationStatus, 'navigation/status', LATCHED)
        node.create_service(SetPath, 'navigation/set_path', self.set_path, callback_group=group)
        for name in ('start', 'stop'):
            node.create_service(Trigger, f'navigation/{name}', self.trigger(name),
                                callback_group=group)  # fmt: skip
        node.create_timer(0.05, lambda: self.status.publish(NavigationStatus(state=self.state)))

    def set_path(self, request, response):
        time.sleep(self.delay)
        self.paths.append(list(request.waypoints))
        response.success = True
        return response

    def trigger(self, name):
        def handle(request, response):
            self.calls.append(name)
            self.state = NavigationStatus.FOLLOWING if name == 'start' else INACTIVE
            response.success = True
            return response

        return handle


def start_rig(name, delay=0.0, hidden=False, params=()):
    planner = PlannerNode(parameter_overrides=list(params))
    world = World(name, pose=(2.0, 4.0, 0.0))
    world.hidden = hidden
    follower = FakeFollower(world.node, delay)
    world.node.create_publisher(OccupancyGrid, 'map', LATCHED).publish(room_map())
    status = Collector(world.node, PlannerStatus, 'planner/status', LATCHED)
    spinner = spin(planner, world.node, threads=6)
    assert wait_for(lambda: planner.grid is not None, 5.0)
    assert hidden or wait_for(lambda: planner.robot_pose() is not None, 5.0)
    return planner, world, follower, status, spinner


def stop_rig(planner, world, spinner):
    spinner.stop()
    planner.destroy_node()
    world.node.destroy_node()


def last(status):
    return status.last.state if status.last else None


def test_inputs_are_not_in_a_reentrant_group(ros):
    # The QoS event handlers of reentrant subscriptions busy-wake a MultiThreadedExecutor.
    planner = PlannerNode()
    try:
        groups = {
            getattr(s, 'topic_name', None) or s.topic: s.callback_group
            for s in planner.subscriptions
        }
        inputs = [t for t in groups if t.lstrip('/') not in ('tf', 'tf_static')]
        assert {'/map', '/navigation/status', '/perception/safety_scan'} <= set(inputs)
        for topic in inputs:
            assert isinstance(groups[topic], MutuallyExclusiveCallbackGroup), topic
    finally:
        planner.destroy_node()


def test_go_to_arrives_on_the_plan_goal_and_stops(ros):
    """F8/F9: arrival against the plan goal stops the follower."""
    planner, world, follower, status, spinner = start_rig('planner_world_a')
    try:
        node = world.node
        result = call(spinner, node, GoTo, 'planner/go_to', x=8.0, y=4.0, yaw=math.pi / 2)
        assert result.success, result.message
        path = follower.paths[-1]
        assert any(4.9 < w.x < 5.1 and 0.5 < w.y < 1.7 for w in path), 'not through the door'
        assert path[-1].yaw == math.pi / 2 and follower.calls == ['start']
        follower.state = NavigationStatus.GOAL_REACHED
        time.sleep(0.3)
        assert last(status) == P.FOLLOWING
        world.pose = (8.0, 4.0, math.pi / 2)
        assert wait_for(lambda: last(status) == P.ARRIVED, 3.0)
        assert wait_for(lambda: follower.calls[-1] == 'stop', 2.0)
        preview = call(spinner, node, PlanPath, 'planner/plan', x=2.0, y=4.0, yaw=0.0)
        assert preview.success and len(follower.paths) == 1
        assert planner.costmap is not None
        margin = Parameter('costmap.margin', value=0.2)
        assert planner.set_parameters([margin])[0].successful
        assert planner.costmap is None  # F15: rebuilt with the new parameters
        off = call(spinner, node, GoTo, 'planner/go_to', x=20.0, y=4.0, yaw=0.0)
        assert not off.success and 'outside the map' in off.message
        assert not call(spinner, node, GoTo, 'planner/go_to', x=math.nan).success
    finally:
        stop_rig(planner, world, spinner)


def test_blocked_replans_and_blind_scan_fails(ros):
    """F1: a blind safety scan is never read as clear when replanning: the goal fails."""
    planner, world, follower, status, spinner = start_rig('planner_world_b')
    try:
        assert call(spinner, world.node, GoTo, 'planner/go_to', x=8.0, y=2.0, yaw=0.0).success
        follower.state = NavigationStatus.BLOCKED
        assert wait_for(lambda: len(follower.paths) == 2, 6.0), 'no replan'
        follower.state = NavigationStatus.FOLLOWING
        world.blind = True
        time.sleep(0.3)
        follower.state = NavigationStatus.BLOCKED
        assert wait_for(lambda: last(status) == P.FAILED, 6.0)
        assert 'blind' in status.last.message
        assert wait_for(lambda: follower.calls[-1] == 'stop', 3.0)
    finally:
        stop_rig(planner, world, spinner)


def test_a_blind_rear_fails_a_replan_only_when_the_path_starts_backward(ros):
    """A 270 deg scanner: a replan ahead goes on; one that starts into the blind rear fails."""
    planner, world, follower, status, spinner = start_rig('planner_world_g')
    try:
        world.unseen = (135.0, 225.0)
        time.sleep(0.3)
        assert call(spinner, world.node, GoTo, 'planner/go_to', x=4.0, y=4.0, yaw=0.0).success
        follower.state = NavigationStatus.BLOCKED
        assert wait_for(lambda: len(follower.paths) == 2, 6.0), status.last.message
        follower.state = NavigationStatus.FOLLOWING
        assert call(spinner, world.node, GoTo, 'planner/go_to', x=0.8, y=4.0, yaw=math.pi).success
        follower.state = NavigationStatus.BLOCKED
        assert wait_for(lambda: last(status) == P.FAILED, 6.0)
        assert 'without data' in status.last.message
    finally:
        stop_rig(planner, world, spinner)


def test_the_replan_checks_the_path_start_with_the_turn_margin_parameter(ros, monkeypatch):
    margins = []
    monkeypatch.setattr(planner_node, 'starts_unseen', lambda *a: margins.append(a[-1]) or False)
    params = [Parameter('blind.turn_margin_m', value=0.07)]
    planner, world, follower, status, spinner = start_rig('planner_world_m', params=params)
    try:
        world.unseen = (135.0, 225.0)
        time.sleep(0.3)
        assert call(spinner, world.node, GoTo, 'planner/go_to', x=4.0, y=4.0, yaw=0.0).success
        follower.state = NavigationStatus.BLOCKED
        assert wait_for(lambda: len(follower.paths) == 2, 6.0), status.last.message
        assert margins and margins[-1] == 0.07
    finally:
        stop_rig(planner, world, spinner)


def test_a_replan_waits_for_the_robot_pose(ros):
    """A robot pose late at the replan (TF lag under load) is waited for, not a failed goal."""
    planner, world, follower, status, spinner = start_rig('planner_world_f')
    try:
        assert call(spinner, world.node, GoTo, 'planner/go_to', x=8.0, y=2.0, yaw=0.0).success
        world.hidden = True
        follower.state = NavigationStatus.BLOCKED
        assert wait_for(lambda: last(status) in (P.REPLANNING, P.FAILED), 6.0)
        world.hidden = False
        assert wait_for(lambda: len(follower.paths) == 2, 3.0), status.last.message
        assert last(status) != P.FAILED
    finally:
        stop_rig(planner, world, spinner)


def test_cancel_is_not_blocked_by_a_slow_send(ros):
    """F10: cancel answers at once while go_to waits for the follower, and nothing starts."""
    planner, world, follower, status, spinner = start_rig('planner_world_c', delay=2.0)
    try:
        client = world.node.create_client(GoTo, 'planner/go_to')
        assert client.wait_for_service(timeout_sec=3.0)
        future = client.call_async(GoTo.Request(x=8.0, y=2.0, yaw=0.0))
        assert wait_for(lambda: last(status) == P.PLANNING, 3.0)
        time.sleep(0.5)
        began = time.monotonic()
        assert call(spinner, world.node, Trigger, 'planner/cancel').success
        assert time.monotonic() - began < 1.0
        assert wait_for(future.done, 5.0) and not future.result().success
        assert 'start' not in follower.calls and last(status) == P.CANCELLED
    finally:
        stop_rig(planner, world, spinner)


def test_go_to_waits_for_the_robot_pose(ros):
    """go_to right after LOCALIZED: the pose comes late; services and status keep running."""
    planner, world, follower, status, spinner = start_rig('planner_world_d', hidden=True)
    try:
        client = world.node.create_client(GoTo, 'planner/go_to')
        assert client.wait_for_service(timeout_sec=3.0)
        future = client.call_async(GoTo.Request(x=8.0, y=4.0, yaw=0.0))
        assert wait_for(lambda: last(status) == P.PLANNING, 3.0)
        received = len(status.messages)
        time.sleep(1.0)
        assert not future.done(), 'refused without waiting for the pose'
        assert len(status.messages) > received, 'status timer blocked while waiting'
        world.hidden = False
        assert wait_for(future.done, 5.0)
        assert future.result().success, future.result().message
        assert follower.calls == ['start'] and last(status) == P.FOLLOWING
    finally:
        stop_rig(planner, world, spinner)


def test_plan_refused_after_the_pose_wait_and_cancel_ends_the_wait(ros):
    """No pose within pose_wait_sec: refused; planner/cancel ends a go_to waiting for it."""
    planner, world, follower, status, spinner = start_rig('planner_world_e', hidden=True)
    try:
        assert planner.set_parameters([Parameter('pose_wait_sec', value=0.5)])[0].successful
        began = time.monotonic()
        plan = call(spinner, world.node, PlanPath, 'planner/plan', x=8.0, y=4.0, yaw=0.0)
        assert 0.45 <= time.monotonic() - began < 3.0
        assert not plan.success and 'robot pose unknown' in plan.message
        assert 'within 0.5 s' in plan.message
        assert planner.set_parameters([Parameter('pose_wait_sec', value=10.0)])[0].successful
        client = world.node.create_client(GoTo, 'planner/go_to')
        future = client.call_async(GoTo.Request(x=8.0, y=4.0, yaw=0.0))
        assert wait_for(lambda: last(status) == P.PLANNING, 3.0)
        began = time.monotonic()
        assert call(spinner, world.node, Trigger, 'planner/cancel').success
        assert wait_for(future.done, 2.0) and not future.result().success
        assert time.monotonic() - began < 2.0 and last(status) == P.CANCELLED
        assert not follower.paths and 'start' not in follower.calls
    finally:
        stop_rig(planner, world, spinner)


def topics(node) -> set:
    return {getattr(s, 'topic_name', None) or s.topic for s in node.subscriptions}


def idle(planner) -> bool:
    return not {'/tf', '/tf_static', '/perception/safety_scan'} & topics(planner)


def test_an_idle_planner_holds_no_tf_scan_or_monitor_until_a_goal(ros, monkeypatch):
    """IDLE_SEC after the last goal: no /tf, no safety scan, no monitor; go_to takes them."""
    monkeypatch.setattr(goal_inputs, 'IDLE_SEC', 0.5)
    planner = PlannerNode()
    try:
        assert '/tf' not in topics(planner)  # no listener built at the start
        assert planner.goal_inputs.monitor.is_canceled()
    finally:
        planner.destroy_node()
    planner, world, follower, status, spinner = start_rig('planner_world_idle')
    try:
        node = world.node
        assert wait_for(lambda: idle(planner), 3.0)
        began = time.monotonic()
        result = call(spinner, node, GoTo, 'planner/go_to', x=8.0, y=4.0, yaw=0.0)
        assert result.success, result.message
        assert {'/tf', '/perception/safety_scan'} <= topics(planner)
        assert not planner.goal_inputs.monitor.is_canceled()
        follower.state = NavigationStatus.BLOCKED
        assert wait_for(lambda: len(follower.paths) == 2, 6.0), status.last.message
        assert planner.scan[3] > began  # the replan read a scan received after go_to
        # FOLLOWING comes after navigation/start answers, which follows the second set_path
        assert wait_for(lambda: last(status) == P.FOLLOWING, 2.0), last(status)
        assert not idle(planner)
        assert call(spinner, node, Trigger, 'planner/cancel').success
        assert wait_for(planner.goal_inputs.monitor.is_canceled, 1.0)
        assert wait_for(lambda: idle(planner), 3.0)
    finally:
        stop_rig(planner, world, spinner)


@pytest.mark.parametrize('topic', ['/perception/safety_scan', '/tf'])
def test_an_input_released_after_the_wait_is_skipped(ros, monkeypatch, topic):
    """Foxy and Humble raise InvalidHandle from its take (the node exited); run() skips it."""
    take_as_foxy_and_humble(monkeypatch)
    planner = PlannerNode()
    world = World('planner_world_take', pose=(2.0, 4.0, 0.0))
    FakeFollower(world.node)
    world.node.create_publisher(OccupancyGrid, 'map', LATCHED).publish(room_map())
    spinners = [spin(world.node)]
    executor = compat.make_executor(4)  # as main() spins the planner
    executor.add_node(planner)
    try:
        planner.robot_pose()  # the TF listener, as for a goal
        handler = ready_handler(executor, topic)
        inputs = planner.goal_inputs
        inputs.idle_since = inputs.used_at = monotonic() - 2 * goal_inputs.IDLE_SEC
        inputs.tidy(active=False)
        assert idle(planner)
        handler()  # what a worker thread does with the message the wait found
        assert handler.done() and handler.exception() is None
        spinners.append(Spinner(executor))
        began = monotonic()
        result = call(spinners[0], world.node, GoTo, 'planner/go_to', x=8.0, y=4.0, yaw=0.0)
        assert result.success, result.message
        # the scan subscribed again (planner.scan is None only before the first one)
        assert wait_for(lambda: planner.scan is not None and planner.scan[3] > began, 2.0)
    finally:
        for spinner in spinners:
            spinner.stop()
        planner.destroy_node()
        world.node.destroy_node()


def test_a_plan_after_the_release_waits_for_the_pose(ros, monkeypatch):
    """planner/plan builds the listener again: no pose within pose_wait_sec fails, one is used."""
    monkeypatch.setattr(goal_inputs, 'IDLE_SEC', 0.5)
    planner, world, follower, _, spinner = start_rig('planner_world_idle_e', hidden=True)
    try:
        assert planner.set_parameters([Parameter('pose_wait_sec', value=0.5)])[0].successful
        assert wait_for(lambda: idle(planner), 3.0)
        began = time.monotonic()
        plan = call(spinner, world.node, PlanPath, 'planner/plan', x=8.0, y=4.0, yaw=0.0)
        assert 0.45 <= time.monotonic() - began < 3.0
        assert not plan.success and 'robot pose unknown' in plan.message
        assert wait_for(lambda: idle(planner), 3.0)
        world.hidden = False
        assert planner.set_parameters([Parameter('pose_wait_sec', value=5.0)])[0].successful
        plan = call(spinner, world.node, PlanPath, 'planner/plan', x=8.0, y=4.0, yaw=0.0)
        assert plan.success, plan.message
        assert not follower.paths and wait_for(lambda: idle(planner), 3.0)
    finally:
        stop_rig(planner, world, spinner)


def test_status_at_status_hz_with_the_remaining_length_from_the_pose_during_a_goal(ros):
    planner, world, _, status, spinner = start_rig('planner_world_status')
    try:
        count = len(status.messages)
        time.sleep(2.0)
        assert 3 <= len(status.messages) - count <= 6  # status_hz 2
        assert last(status) == P.IDLE and status.last.remaining == 0.0
        assert call(spinner, world.node, GoTo, 'planner/go_to', x=8.0, y=4.0, yaw=0.0).success
        assert wait_for(lambda: last(status) == P.FOLLOWING, 2.0)
        full = status.last.path_length
        assert status.last.remaining == pytest.approx(full, abs=0.3)
        world.pose = (5.0, 1.1, 0.0)  # in the door, about half way
        assert wait_for(lambda: status.last.remaining < full - 2.0, 3.0)
        assert call(spinner, world.node, Trigger, 'planner/cancel').success
        assert wait_for(lambda: last(status) == P.CANCELLED, 2.0)
        world.pose = (8.0, 4.0, 0.0)
        count = len(status.messages)
        assert wait_for(lambda: len(status.messages) >= count + 2, 3.0)
        assert status.last.remaining == status.last.path_length  # no pose after the goal
    finally:
        stop_rig(planner, world, spinner)
