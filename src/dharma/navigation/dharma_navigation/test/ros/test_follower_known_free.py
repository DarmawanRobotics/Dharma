"""path_follower_node with the known-free rule: capped toward unseen space, WARN without it."""

from __future__ import annotations

import math

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.parameter import Parameter
from ros_rig import call
from std_srvs.srv import Trigger
from test_path_follower_node import line, moving, start_rig

from dharma_interfaces.msg import SectorScan
from dharma_interfaces.srv import SetPath
from dharma_utils.testing import Collector, wait_for

NAME = 'path_follower: known-free rule'
N = 36  # the World's safety scan layout


def status_of(diagnostics) -> DiagnosticStatus | None:
    for msg in reversed(diagnostics.messages):
        for status in msg.status:
            if status.name.endswith(NAME):
                return status
    return None


def publish_unseen(world, ranges, frame='base_link', late_sec=0.0):
    """Publish safety_unseen at 10 Hz, stamped late_sec before now."""
    pub = world.node.create_publisher(SectorScan, 'perception/safety_unseen', 10)

    def publish():
        msg = SectorScan(angle_min=-math.pi, angle_increment=2 * math.pi / N, range_max=8.0)
        msg.header.frame_id = frame
        stamp = world.node.get_clock().now().nanoseconds - int(late_sec * 1e9)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        msg.ranges = [float(r) for r in ranges]
        pub.publish(msg)

    return world.node.create_timer(0.1, publish)


def started(name: str, *params):
    params = [Parameter('known_free.enabled', value=True), *params]
    follower, world, cmds, _status, spinner = start_rig(name, params=params)
    diagnostics = Collector(world.node, DiagnosticArray, 'diagnostics', 10)
    node = world.node
    assert call_ok(spinner, node, SetPath, 'navigation/set_path', waypoints=line())
    assert wait_for(lambda: follower.pose_input() is not None, 5.0)
    return follower, world, cmds, spinner, diagnostics


def call_ok(spinner, node, srv, name, **fields) -> bool:
    return call(spinner, node, srv, name, **fields).success


def test_without_safety_unseen_it_warns_and_drives_on(ros):
    follower, world, cmds, spinner, diagnostics = started('known_free_world_a')
    try:
        assert call_ok(spinner, world.node, Trigger, 'navigation/start')
        assert wait_for(lambda: moving(cmds), 5.0)  # inactive rule: no stop
        assert wait_for(lambda: (status_of(diagnostics) or DiagnosticStatus()).level
                        == DiagnosticStatus.WARN, 3.0)  # fmt: skip
        timer = publish_unseen(world, [8.0] * N, late_sec=2.0)  # older than the scan
        assert wait_for(lambda: 'older than' in status_of(diagnostics).message, 3.0)
        timer.cancel()
        publish_unseen(world, [8.0] * N, frame='odom')
        assert wait_for(lambda: 'frame' in status_of(diagnostics).message, 3.0)
        assert status_of(diagnostics).level == DiagnosticStatus.WARN  # never ERROR
    finally:
        spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()


def test_unseen_space_ahead_caps_the_speed_and_reports_ok(ros):
    params = (Parameter('known_free.unseen_speed', value=0.1),)
    follower, world, cmds, spinner, diagnostics = started('known_free_world_b', *params)
    try:
        ahead = [0.05 if abs(-180.0 + (i + 0.5) * 10.0) < 40.0 else 8.0 for i in range(N)]
        publish_unseen(world, ahead)
        assert wait_for(
            lambda: (status_of(diagnostics) or DiagnosticStatus()).level == DiagnosticStatus.OK,
            3.0,
        )
        assert call_ok(spinner, world.node, Trigger, 'navigation/start')
        assert wait_for(lambda: cmds.last is not None and cmds.last.linear.x > 0.05, 5.0)
        assert wait_for(lambda: len(cmds.messages) > 40, 5.0)
        assert max(m.linear.x for m in cmds.messages) <= 0.1 + 1e-3  # ISO 3691-4 cap
    finally:
        spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()


def test_the_make_room_parameters_reach_the_follower(ros):
    params = (
        Parameter('make_room.enabled', value=True),
        Parameter('make_room.on_emergency', value=True),
        Parameter('make_room.speed', value=0.2),
        Parameter('make_room.max_distance', value=0.6),
        Parameter('make_room.attempts', value=3),
        Parameter('make_room.pre_turn_distance', value=0.1),
        Parameter('make_room.pre_turn_near', value=0.3),
        Parameter('make_room.pre_turn_min_deg', value=45),  # an integer for a float: accepted
    )
    follower, world, _cmds, spinner, _diagnostics = started('known_free_world_c', *params)
    try:
        room = follower.config.make_room
        assert room.enabled and room.on_emergency
        assert (room.speed, room.max_distance, room.attempts) == (0.2, 0.6, 3)
        assert (room.pre_turn_distance, room.pre_turn_near, room.pre_turn_min_deg) == (
            0.1,
            0.3,
            45.0,
        )
        assert follower.follower.config.make_room == room  # the core follower has them too
        # live: switched off and on again while it runs (ros2 param set), the next tick has it
        live = [
            Parameter('make_room.enabled', value=False),
            Parameter('make_room.pre_turn_distance', value=0.0),
        ]
        assert all(r.successful for r in follower.set_parameters(live))
        assert not follower.follower.config.make_room.enabled
        assert follower.follower.config.make_room.pre_turn_distance == 0.0
        assert follower.set_parameters([Parameter('make_room.enabled', value=True)])[0].successful
        assert follower.follower.config.make_room.enabled
        too_far = Parameter('make_room.pre_turn_distance', value=0.9)  # beyond its range
        assert not follower.set_parameters([too_far])[0].successful
    finally:
        spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()


def test_the_retreat_parameters_reach_the_follower_and_are_live(ros):
    params = (
        Parameter('retreat.enabled', value=True),
        Parameter('retreat.after_sec', value=1.5),
        Parameter('retreat.speed', value=0.12),
        Parameter('retreat.distance', value=0.25),
        Parameter('retreat.max_angle_deg', value=45),  # an integer for a float: accepted
        Parameter('retreat.escape_max_deg', value=135.0),
        Parameter('retreat.attempts', value=3),
        Parameter('retreat.timeout_sec', value=5.0),
    )
    follower, world, _cmds, spinner, _diagnostics = started('known_free_world_d', *params)
    try:
        retreat = follower.config.retreat
        assert retreat.enabled
        assert (retreat.after_sec, retreat.speed, retreat.distance) == (1.5, 0.12, 0.25)
        assert (retreat.max_angle_deg, retreat.attempts, retreat.timeout_sec) == (45.0, 3, 5.0)
        assert retreat.escape_max_deg == 135.0
        assert follower.follower.config.retreat == retreat  # the core follower has them too
        # live: switched off while it runs (ros2 param set), the next tick has it
        live = [
            Parameter('retreat.enabled', value=False),
            Parameter('retreat.distance', value=0.4),
        ]
        assert all(r.successful for r in follower.set_parameters(live))
        assert not follower.follower.config.retreat.enabled
        assert follower.follower.config.retreat.distance == 0.4
        sideways = Parameter('retreat.max_angle_deg', value=90.0)  # never purely sideways
        assert not follower.set_parameters([sideways])[0].successful
        assert follower.follower.config.retreat.max_angle_deg == 45.0
        short = Parameter('retreat.escape_max_deg', value=30.0)  # 0 or >= max_angle_deg
        assert not follower.set_parameters([short])[0].successful
        assert follower.follower.config.retreat.escape_max_deg == 135.0
    finally:
        spinner.stop()
        follower.destroy_node()
        world.node.destroy_node()
