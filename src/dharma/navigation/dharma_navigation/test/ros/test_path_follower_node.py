"""path_follower_node in-process: commands on control/nav_cmd_vel, pause reasons, zeros."""

from __future__ import annotations

import time

from geometry_msgs.msg import Twist
from rclpy.parameter import Parameter
from ros_rig import World, call, measured_robot, spin
from std_srvs.srv import Trigger

from dharma_interfaces.msg import ControlStatus, NavigationStatus, Waypoint
from dharma_interfaces.srv import SetPath
from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.path_follower_node import PathFollowerNode
from dharma_utils.ros import LATCHED
from dharma_utils.testing import Collector, wait_for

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


def start_rig(world_name, hidden=False):
    params = [Parameter('require_localization', value=False)]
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
