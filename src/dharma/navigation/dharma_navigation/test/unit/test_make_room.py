"""Making room for a turn in place of a robot that creeps forward while it turns."""

from __future__ import annotations

from dataclasses import replace
import math

from creep_rig import (
    END,
    FP,
    MAKING,
    ROBOT,
    CreepRig,
    config,
    making,
    rig_at_the_end,
    route,
    wall,
)
import numpy as np
import pytest
from rig import S
from sim import block

from dharma_navigation.core.config.shift import PathShiftConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.path.route import Route
from dharma_utils.io import RoutePoint
from dharma_utils.math import Pose2D, angle_diff
from dharma_utils.robot import Limits, RobotProfile
from dharma_utils.safety import UnseenSpace


def test_it_backs_up_the_distance_the_sweep_needs_then_turns_without_touching():
    rig = rig_at_the_end()
    start = rig.run(10.0, until=making)
    assert making(start), start.report.message
    planned, x0 = rig.follower.make_room.distance, rig.pose.x
    assert 0.1 < planned <= 0.5
    made = rig.run(10.0, until=lambda d: not making(d))
    assert made.report.message.startswith('made room'), made.report.message
    assert 'attempt 1/2' in made.report.message
    assert x0 - rig.pose.x >= planned - 0.03
    rig.run(20.0, until=lambda d: d.report.state is S.GOAL_REACHED)
    assert rig.state is S.GOAL_REACHED, rig.decisions[-1].report.message
    assert rig.follower.make_room.attempts == 1
    assert min(rig.gaps) > 0.0  # never touched the wall, creeping included
    speeds = [c.vx for c in rig.commands if c.vx < 0.0]
    assert speeds and min(speeds) >= -0.15 - 1e-9  # make_room.speed


def test_it_backs_up_no_faster_than_backtrack_and_the_known_free_cap():
    cfg = config(speed=0.3)
    cfg = replace(cfg, backtrack=replace(cfg.backtrack, speed=0.1))
    rig = rig_at_the_end(cfg)
    rig.run(10.0, until=making)
    rig.run(10.0, until=lambda d: not making(d))
    assert min(c.vx for c in rig.commands) >= -0.1 - 1e-9


def test_the_back_up_goes_the_whole_distance_after_the_wall_is_no_longer_seen():
    rig = rig_at_the_end()
    rig.run(10.0, until=making)
    x0, planned = rig.pose.x, rig.follower.make_room.distance
    rig.obstacles = np.zeros((0, 2))  # in the self-filter band: gone from the scan
    decision = rig.run(10.0, until=lambda d: not making(d))
    assert decision.report.message.startswith('made room'), decision.report.message
    assert x0 - rig.pose.x >= planned - 0.03


def test_forward_coasting_counts_nothing():
    rig = rig_at_the_end()
    rig.run(10.0, until=making)
    room = rig.follower.make_room
    x0 = rig.pose.x
    rig.settle, rig.creep = 2.0, 0.3  # it still walks forward, faster than it backs
    for _ in range(20):
        rig.tick()
        assert room.done <= max(0.0, x0 - rig.pose.x) + 0.02
    assert room.active  # it has not backed the distance: still at it


def test_no_back_up_into_unseen_space_behind():
    n = 360
    theta = -math.pi + (np.arange(n) + 0.5) * 2.0 * math.pi / n
    ranges = np.where(np.abs(theta) > math.radians(140.0), 0.05, 8.0)
    rig = rig_at_the_end(config(known_free=True))
    rig.unknown = UnseenSpace.of(FP, -math.pi, 2.0 * math.pi / n, ranges, 8.0)
    rig.run(12.0)
    assert not any(making(d) for d in rig.decisions)
    assert 'no room to turn' in rig.follower.block_note
    assert min(rig.gaps) > 0.0


def test_no_back_up_toward_an_obstacle_behind():
    rig = rig_at_the_end()
    rig.obstacles = np.vstack((wall(), block(END - 0.9, END - 0.8, -1.0, 1.0)))
    rig.run(12.0)
    assert not any(making(d) for d in rig.decisions)
    assert min(rig.gaps) > 0.0


def test_off_by_default_and_a_pivot_robot_needs_none():
    rig = rig_at_the_end(config(enabled=False))
    rig.run(12.0)
    assert not any(making(d) for d in rig.decisions)
    assert rig.state is not S.GOAL_REACHED  # it waits (backtrack or BLOCKED)
    pivot = RobotProfile(footprint=FP, limits=Limits(max_vx=0.8, max_vy=0.4, max_wz=1.0))
    rig = rig_at_the_end(robot=pivot)
    rig.run(15.0, until=lambda d: d.report.state is S.GOAL_REACHED)
    assert rig.state is S.GOAL_REACHED
    assert not any(making(d) for d in rig.decisions)


def test_the_attempts_and_the_timeout_bound_it():
    rig = rig_at_the_end(config(attempts=1, timeout_sec=1.0))
    rig.run(10.0, until=making)
    behind = rig.pose.x - FP.rear - 0.4  # someone steps in behind: the rear is held
    rig.obstacles = np.vstack((wall(), block(behind - 0.1, behind, -1.0, 1.0)))
    rig.run(30.0)
    messages = [d.report.message for d in rig.decisions]
    assert any('waiting: the space behind is not known free' in m for m in messages)
    assert any(m.startswith('making room: timeout') for m in messages)
    starts = [i for i in range(1, len(messages)) if MAKING in messages[i]
              and MAKING not in messages[i - 1]]  # fmt: skip
    assert len(starts) == 1
    assert 'made room 1 times' in rig.follower.block_note
    assert min(rig.gaps) > 0.0


def test_while_following_it_backs_along_the_trail_and_rewinds_it():
    line = Route.from_points([RoutePoint(0.1 * i, 0.0, 0.0) for i in range(61)])
    rig = CreepRig(line, config(max_distance=0.8), robot=ROBOT)
    assert rig.follower.start(rig.pose)[0]
    rig.run(20.0, until=lambda d: rig.pose.x > 2.0)
    follower, trail = rig.follower, rig.follower.backtrack.trail
    rig.obstacles = block(rig.pose.x + FP.front + 0.12, rig.pose.x + 0.7, -1.5, 1.5)
    following = follower._following

    def corner(inputs, pose):
        """A corner turning right onto the next leg (as CornerTurn reports it)."""
        follower.turn_wanted = angle_diff(-math.pi / 2.0, pose.yaw)
        if abs(follower.turn_wanted) < math.radians(5.0):
            return following(inputs, pose)
        return Command(0.0, 0.0, -0.5), 'turning onto the next leg'

    follower._following = corner
    rig.run(5.0, until=making)
    room = follower.make_room
    assert room.active and room.on_trail
    length = trail.length
    rig.run(10.0, until=lambda d: not making(d))
    assert trail.poses and trail.length == pytest.approx(length - room.done, abs=0.02)
    rig.run(10.0, until=lambda d: abs(angle_diff(-math.pi / 2.0, rig.pose.yaw)) < 0.1)
    assert abs(angle_diff(-math.pi / 2.0, rig.pose.yaw)) < 0.1
    assert room.attempts == 1 and min(rig.gaps) > 0.0
    assert follower.phase is S.FOLLOWING


@pytest.mark.parametrize('yaw', [math.pi / 2.0, -math.pi / 2.0])
def test_left_and_right_turns_both_end_at_the_goal(yaw):
    rig = rig_at_the_end(yaw=yaw)
    rig.run(30.0, until=lambda d: d.report.state is S.GOAL_REACHED)
    assert rig.state is S.GOAL_REACHED, rig.decisions[-1].report.message
    assert min(rig.gaps) > 0.0


@pytest.mark.parametrize(('enabled', 'on_emergency'), [(True, True), (True, False), (False, True)])
def test_an_emergency_that_holds_the_turn_backs_it_up_only_with_on_emergency(
    enabled, on_emergency
):
    """The S10 holds every motion on an emergency; make_room.on_emergency backs a turn up."""
    slide = PathShiftConfig(emergency_slide=False)
    cfg = replace(config(enabled, on_emergency=on_emergency), path_shift=slide)
    rig = CreepRig(route(), cfg, robot=ROBOT)
    rig.pose = Pose2D(END - 0.02, 0.0, 0.0)
    rig.obstacles = block(END + FP.front + 0.6, END + FP.front + 0.7, -1.5, 1.5)
    assert rig.follower.start(rig.pose)[0]
    rig.run(5.0, until=lambda d: abs(rig.commands[-1].wz) > 0.05)  # turning in place
    rig.emergency_zone = (5.0, 60.0)  # the creep of the turn: something within the cone
    rig.run(1.0)
    messages = [d.report.message for d in rig.decisions]
    backs_up = enabled and on_emergency
    assert any(MAKING in m for m in messages) is backs_up
    assert any(m.startswith('EMERGENCY') for m in messages) is not backs_up
    assert min(rig.gaps) > 0.0
