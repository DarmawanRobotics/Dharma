"""path_follower_node in-process: commands on control/nav_cmd_vel, pause reasons, zeros."""

from __future__ import annotations

import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import pytest
from rclpy.parameter import Parameter
from ros_rig import World, call, measured_robot, ready_handler, spin, take_as_foxy_and_humble
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

from dharma_interfaces.msg import ControlStatus, NavigationStatus, Waypoint
from dharma_interfaces.srv import SetPath
from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.path_follower_node import PathFollowerNode
from dharma_navigation.utils import outputs, pose_source
from dharma_utils.ros import LATCHED, compat
from dharma_utils.ros.time import monotonic
from dharma_utils.testing import Collector, Spinner, wait_for

S = NavigationStatus


def line(n=60):
    return [Waypoint(x=0.1 * i, y=0.0, yaw=0.0, dwell_sec=0.0) for i in range(n)]


def moving(cmds) -> bool:
    last = cmds.last
    return last is not None and abs(last.linear.x) > 0.05


def neutral(m) -> bool:
    return m.linear.x == m.linear.y == m.angular.z == 0.0


def zero(cmds) -> bool:
    last = cmds.last
    return last is not None and last.linear.x == last.linear.y == last.angular.z == 0.0


def start_rig(world_name, hidden=False, params=()):
    params = [Parameter('require_localization', value=False), *params]
    follower = PathFollowerNode(parameter_overrides=measured_robot() + params)
    world = World(world_name)
    world.hidden = hidden
    cmds = Collector(world.node, Twist, 'control/nav_cmd_vel')
    status = Collector(world.node, NavigationStatus, 'navigation/status', LATCHED)
    return follower, world, cmds, status, spin(follower, world.node)


def test_follow_pause_estop_resume_and_shutdown(ros):
    """F2/F14/F16/F18: nav_cmd_vel commands, zero on every hold, neutral until armed."""
    follower, world, cmds, status, spinner = start_rig('follower_world_a')
    try:
        node = world.node
        assert call(spinner, node, SetPath, 'navigation/set_path', waypoints=line()).success
        assert not call(spinner, node, SetPath, 'navigation/set_path', waypoints=line(1)).success
        assert wait_for(lambda: follower.pose_input() is not None, 5.0)
        assert call(spinner, node, Trigger, 'navigation/start').success
        assert wait_for(lambda: moving(cmds), 5.0), status.last
        assert status.last.state == S.FOLLOWING
        assert call(spinner, node, Trigger, 'navigation/pause').success
        assert wait_for(lambda: zero(cmds) and status.last.state == S.PAUSED, 2.0)
        assert call(spinner, node, Trigger, 'navigation/resume').success
        assert wait_for(lambda: moving(cmds), 3.0)
        control = node.create_publisher(ControlStatus, 'control/status', LATCHED)
        control.publish(ControlStatus(estop=True, armed=False))
        assert wait_for(lambda: list(status.last.pause_reasons) == ['estop'], 2.0)
        assert zero(cmds)
        assert not call(spinner, node, Trigger, 'navigation/resume').success
        control.publish(ControlStatus(estop=False, armed=False))  # released, not re-armed yet
        assert wait_for(lambda: call(spinner, node, Trigger, 'navigation/resume').success, 2.0)
        assert wait_for(lambda: list(status.last.pause_reasons) == ['disarmed'], 2.0)
        count = len(cmds.messages)
        assert wait_for(lambda: len(cmds.messages) >= count + 3, 2.0)
        assert all(neutral(m) for m in cmds.messages[count:])  # they arm navigation in the mux
        control.publish(ControlStatus(estop=False, armed=True))
        assert wait_for(lambda: moving(cmds), 3.0)
        world.blind = True
        assert wait_for(lambda: zero(cmds) and 'SCAN_BLIND' in status.last.message, 2.0)
        world.blind = False
        assert call(spinner, node, Trigger, 'navigation/stop').success
        assert wait_for(lambda: zero(cmds) and status.last.state == S.INACTIVE, 2.0)
        count = len(cmds.messages)
        follower.run_shutdown_hooks()
        assert wait_for(lambda: len(cmds.messages) >= count + 1, 2.0) and zero(cmds)
    finally:
        spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()


def test_a_blind_rear_lets_auto_drive_forward(ros):
    """A 270 deg scanner: the rear without data does not lie ahead, so the follower drives."""
    follower, world, cmds, status, spinner = start_rig('follower_world_e')
    try:
        world.unseen = (135.0, 225.0)
        node = world.node
        assert call(spinner, node, SetPath, 'navigation/set_path', waypoints=line()).success
        assert wait_for(lambda: follower.pose_input() is not None, 5.0)
        assert call(spinner, node, Trigger, 'navigation/start').success
        assert wait_for(lambda: moving(cmds), 5.0), status.last
        assert status.last.state == S.FOLLOWING
        world.unseen = (-45.0, 45.0)
        assert wait_for(lambda: zero(cmds), 3.0), status.last
    finally:
        spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()


def test_invalid_parameters_are_rejected(ros):
    """F11: out-of-range or inconsistent values are refused, the old value is kept."""
    follower, world, _, _, spinner = start_rig('follower_world_b')
    try:
        bad = follower.set_parameters([Parameter('speed.min_speed', value=5.0)])
        assert not bad[0].successful
        assert not follower.set_parameters([Parameter('speed.accel', value=-1.0)])[0].successful
        assert not follower.set_parameters([Parameter('controller', value='nope')])[0].successful
        stuck = follower.set_parameters([Parameter('safety.tf_timeout_sec', value=2.0)])
        assert not stuck[0].successful  # read-only safety value
        assert follower.config.speed.min_speed == FollowerConfig().speed.min_speed
        assert follower.set_parameters([Parameter('controller', value='pid')])[0].successful
        assert follower.follower.controller_name == 'pid'
    finally:
        spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()


def test_the_turn_parameters_reach_the_follower_and_are_live(ros):
    """turn.pivot_min_rate and turn.coast: given at start, live, out of range refused."""
    params = (Parameter('turn.pivot_min_rate', value=0.6), Parameter('turn.coast', value=0.1))
    follower, world, _, _, spinner = start_rig('follower_world_turn', params=params)
    try:
        turn = follower.config.turn
        assert (turn.pivot_min_rate, turn.coast) == (0.6, 0.1)
        assert follower.follower.config.turn == turn  # the core follower has them too
        off = Parameter('turn.pivot_min_rate', value=0.0)
        assert follower.set_parameters([off])[0].successful
        assert follower.follower.config.turn.pivot_min_rate == 0.0
        assert not follower.set_parameters([Parameter('turn.coast', value=-0.1)])[0].successful
        assert follower.follower.config.turn.coast == 0.1
    finally:
        spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()


def test_start_waits_for_the_robot_pose(ros):
    """start right after LOCALIZED: the pose reaches the follower late; the loop keeps running."""
    follower, world, cmds, status, spinner = start_rig('follower_world_c', hidden=True)
    try:
        node = world.node
        assert call(spinner, node, SetPath, 'navigation/set_path', waypoints=line()).success
        # Every client is discovered before start, so discovery does not use up the pose wait.
        start, pause, resume = (
            node.create_client(Trigger, f'navigation/{name}')
            for name in ('start', 'pause', 'resume')
        )
        assert all(c.wait_for_service(timeout_sec=3.0) for c in (start, pause, resume))
        future = start.call_async(Trigger.Request())
        time.sleep(1.0)
        assert not future.done(), 'refused without waiting for the pose'
        assert spinner.call(pause, Trigger.Request()).success, 'state services blocked'
        assert spinner.call(resume, Trigger.Request()).success
        world.hidden = False
        assert wait_for(future.done, 5.0)
        assert future.result().success, future.result().message
        assert wait_for(lambda: moving(cmds), 5.0), status.last
    finally:
        spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()


def test_start_refused_after_the_pose_wait(ros):
    """No pose within pose_wait_sec: refused with the reason."""
    follower, world, _, _, spinner = start_rig('follower_world_d', hidden=True)
    try:
        node = world.node
        assert follower.set_parameters([Parameter('pose_wait_sec', value=0.5)])[0].successful
        assert call(spinner, node, SetPath, 'navigation/set_path', waypoints=line()).success
        began = time.monotonic()
        reply = call(spinner, node, Trigger, 'navigation/start')
        assert 0.45 <= time.monotonic() - began < 3.0
        assert not reply.success and 'robot pose unknown' in reply.message
    finally:
        spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()


def topics(node) -> set:
    return {getattr(s, 'topic_name', None) or s.topic for s in node.subscriptions}


def released(follower) -> bool:
    return not {'/tf', '/tf_static', '/odom'} & topics(follower)


def test_an_idle_follower_lets_tf_and_odom_go_until_a_start(ros, monkeypatch):
    """No run and no pose wanted for TF_IDLE_SEC: no /tf, no odom; a start takes them again."""
    monkeypatch.setattr(pose_source, 'TF_IDLE_SEC', 0.5)
    follower, world, cmds, status, spinner = start_rig('follower_world_idle')
    try:
        node = world.node
        odom = node.create_publisher(Odometry, 'odom', 10)
        node.create_timer(0.05, lambda: odom.publish(Odometry()))
        assert wait_for(lambda: released(follower), 3.0)
        assert call(spinner, node, SetPath, 'navigation/set_path', waypoints=line()).success
        assert '/odom' in topics(follower)  # for the start that mostly comes next
        assert not {'/tf', '/tf_static'} & topics(follower)  # an idle route change reads no pose
        assert call(spinner, node, Trigger, 'navigation/start').success
        assert {'/tf', '/tf_static', '/odom'} <= topics(follower)
        assert wait_for(lambda: moving(cmds), 5.0), status.last
        assert status.last.state == S.FOLLOWING and cmds.last.linear.x > 0.05
        assert wait_for(lambda: follower.pose_source.twist is not None, 2.0)
        time.sleep(1.0)  # twice TF_IDLE_SEC: a run keeps its inputs
        assert {'/tf', '/odom'} <= topics(follower) and moving(cmds)
        assert call(spinner, node, Trigger, 'navigation/stop').success
        assert wait_for(lambda: zero(cmds) and status.last.state == S.INACTIVE, 2.0)
        assert wait_for(lambda: released(follower), 3.0)
        assert follower.pose_source.twist is None
    finally:
        spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()


def test_a_released_follower_refuses_a_start_without_a_pose(ros, monkeypatch):
    """The start after a release waits pose_wait_sec for TF like any start, then refuses."""
    monkeypatch.setattr(pose_source, 'TF_IDLE_SEC', 0.5)
    params = [Parameter('pose_wait_sec', value=0.5)]
    follower, world, cmds, status, spinner = start_rig('follower_world_idle_d', True, params)
    try:
        node = world.node
        assert call(spinner, node, SetPath, 'navigation/set_path', waypoints=line()).success
        assert wait_for(lambda: released(follower), 3.0)
        began = time.monotonic()
        reply = call(spinner, node, Trigger, 'navigation/start')
        assert 0.45 <= time.monotonic() - began < 3.0
        assert not reply.success and 'robot pose unknown' in reply.message
        assert not moving(cmds) and status.last.state == S.INACTIVE
        assert wait_for(lambda: released(follower), 3.0)
    finally:
        spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()


@pytest.mark.parametrize('topic', ['/odom', '/tf'])
def test_an_input_released_after_the_wait_is_skipped(ros, monkeypatch, topic):
    """Foxy and Humble raise InvalidHandle from its take (the node exited); run() skips it."""
    take_as_foxy_and_humble(monkeypatch)
    follower = PathFollowerNode(parameter_overrides=measured_robot())
    world = World('follower_world_take')
    odom = world.node.create_publisher(Odometry, 'odom', 10)
    world.node.create_timer(0.05, lambda: odom.publish(Odometry()))
    spinners = [spin(world.node)]
    executor = compat.make_executor(2)  # as main() spins the follower
    executor.add_node(follower)
    try:
        follower.pose_input()  # the TF listener, as during a run
        handler = ready_handler(executor, topic)
        follower.pose_source.wanted -= 2 * pose_source.TF_IDLE_SEC
        assert follower.pose_source.release_if_idle(monotonic(), busy=False)
        handler()  # what a worker thread does with the message the wait found
        assert handler.done() and handler.exception() is None
        spinners.append(Spinner(executor))
        follower.pose_source.want()  # odom again, in the input group beside the tick
        assert wait_for(lambda: follower.pose_source.twist is not None, 5.0)
        assert wait_for(lambda: follower.pose_input() is not None, 5.0)
    finally:
        for spinner in spinners:
            spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()


def test_a_follower_with_start_hooks_keeps_its_pose_inputs(ros, monkeypatch):
    """A start with hooks reads the pose again when they answer: TF and odom stay."""
    monkeypatch.setattr(pose_source, 'TF_IDLE_SEC', 0.2)
    params = [Parameter('hooks.start', value=['/robot/ready'])]
    follower, world, _, _, spinner = start_rig('follower_world_hooks', params=params)
    try:
        assert wait_for(lambda: follower.pose_input() is not None, 5.0)
        time.sleep(1.0)
        assert {'/tf', '/tf_static', '/odom'} <= topics(follower)
    finally:
        spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()


def content(msg) -> tuple:
    """navigation/status without its stamp."""
    return (msg.header.frame_id, msg.state, msg.message, list(msg.pause_reasons), msg.index,
            msg.count, msg.remaining, msg.cross_track)  # fmt: skip


def received(status, began: float, seconds: float) -> list:
    """Return the status messages that arrive within seconds from now."""
    count = len(status.messages)
    time.sleep(max(0.0, began + seconds - time.monotonic()))
    return status.messages[count:]


def test_status_every_tick_in_a_run_or_after_news_else_once_a_second(ros):
    """Idle: navigation/status at 1 Hz, unchanged; a request or a change: within a tick."""
    follower, world, _, status, spinner = start_rig('follower_world_status')
    try:
        node = world.node
        assert wait_for(lambda: status.last is not None, 3.0)
        time.sleep(outputs.STATUS_HOLD_SEC + 0.2)
        idle = received(status, time.monotonic(), 3.0)
        assert 2 <= len(idle) <= 4, len(idle)  # HEARTBEAT_SEC 1
        assert all(content(m) == content(idle[0]) for m in idle)
        assert content(idle[0]) == content(status.messages[-len(idle) - 1])
        count = len(status.messages)
        assert call(spinner, node, SetPath, 'navigation/set_path', waypoints=line()).success
        assert wait_for(lambda: len(status.messages) > count, 0.15)  # a new route
        time.sleep(outputs.STATUS_HOLD_SEC + 0.3)  # the next heartbeat is 0.7 s away
        count = len(status.messages)
        assert call(spinner, node, SetPath, 'navigation/set_path', waypoints=line()).success
        assert wait_for(lambda: len(status.messages) > count, 0.15)  # the same: a request only
        assert content(status.last) == content(status.messages[count - 1])
        assert wait_for(lambda: follower.pose_input() is not None, 5.0)
        assert call(spinner, node, Trigger, 'navigation/start').success
        assert wait_for(lambda: status.last.state == S.FOLLOWING, 0.15)
        following = received(status, time.monotonic(), 1.0)
        assert len(following) >= 15  # control_rate 20
        assert call(spinner, node, Trigger, 'navigation/stop').success
        assert wait_for(lambda: status.last.state == S.INACTIVE, 0.15)
        stopped = status.last
        held = received(status, time.monotonic(), outputs.STATUS_HOLD_SEC - 0.1)
        assert len(held) >= 10 and all(content(m) == content(stopped) for m in held)
    finally:
        spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()


def test_markers_are_drawn_only_for_a_subscriber(ros, monkeypatch):
    drawn = []
    draw = outputs.follower_markers
    monkeypatch.setattr(outputs, 'follower_markers', lambda *a: drawn.append(1) or draw(*a))
    follower, world, _, _, spinner = start_rig('follower_world_markers')
    try:
        time.sleep(0.5)
        assert not drawn  # ten ticks, nobody listening
        markers = Collector(world.node, MarkerArray, 'navigation/markers')
        assert wait_for(lambda: markers.last is not None, 3.0)
        assert drawn
    finally:
        spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()
