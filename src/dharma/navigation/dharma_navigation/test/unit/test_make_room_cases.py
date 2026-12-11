"""Making room with a robot that creeps less than the model, the mux, emergencies and the trail."""

from __future__ import annotations

from dataclasses import replace
import math

from creep_rig import FP, ROBOT, CreepRig, config, making, rig_at_the_end, route, wall
import numpy as np
import pytest
from rig import S
from sim import block

from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.config.shift import DetourConfig, PathShiftConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.detour import DetourPlanner
from dharma_navigation.core.follower.guard import MotionGuard
from dharma_navigation.core.path.route import Route
from dharma_navigation.core.shift.path_shift import PathShift
from dharma_utils.io import RoutePoint
from dharma_utils.math import Pose2D
from dharma_utils.safety import UnseenSpace


@pytest.mark.parametrize(('seed', 'bias'), [(1, 0.0), (2, 0.0), (3, 0.05), (4, 0.05)])
def test_a_robot_creeping_less_than_the_model_or_drifting_left_never_touches(seed, bias):
    rig = rig_at_the_end(share=None, seed=seed, bias=bias)  # each turn creeps 0 to the model
    rig.run(40.0, until=lambda d: d.report.state is S.GOAL_REACHED)
    assert rig.state is S.GOAL_REACHED, rig.decisions[-1].report.message
    assert min(rig.gaps) > 0.0


@pytest.mark.parametrize('yaw', [math.pi / 2.0, -math.pi / 2.0])
def test_the_mux_never_holds_a_turn_the_follower_lets_go(yaw):
    rig = rig_at_the_end(yaw=yaw)
    rig.run(30.0, until=lambda d: d.report.state is S.GOAL_REACHED)
    assert rig.state is S.GOAL_REACHED, rig.decisions[-1].report.message
    assert not [cut for cut in rig.mux_cuts if cut[2] == 0.0], rig.mux_cuts
    assert any(making(d) for d in rig.decisions)


def test_without_fresh_safety_unseen_it_neither_starts_nor_backs_up():
    rig = rig_at_the_end(config(known_free=True))
    rig.unknown_lost = True  # safety_unseen stale: the known-free rule is inactive
    rig.run(12.0)
    assert not any(making(d) for d in rig.decisions)
    assert any('known-free rule is inactive' in d.report.message for d in rig.decisions)
    rig = rig_at_the_end(config(known_free=False))  # the rule off: it is not needed
    rig.run(10.0, until=making)
    assert rig.follower.make_room.active


def test_backing_up_waits_while_safety_unseen_is_stale():
    n = 360
    space = UnseenSpace.of(FP, -math.pi, 2.0 * math.pi / n, np.full(n, 8.0), 8.0)
    rig = rig_at_the_end(config(known_free=True))
    rig.unknown = space
    rig.run(10.0, until=making)
    assert rig.follower.make_room.active
    rig.unknown_lost = True
    x = rig.pose.x
    for _ in range(10):
        decision = rig.tick()
        assert 'known-free rule is inactive' in decision.report.message
    assert rig.pose.x >= x - 0.02  # only what was commanded before (no new back-up)


def test_a_person_stepping_in_while_it_drives_straight_holds_it():
    slide = replace(config().path_shift, emergency_slide=False)
    cfg = replace(config(on_emergency=True), path_shift=slide)
    line = Route.from_points([RoutePoint(0.1 * i, 0.0, 0.0) for i in range(41)])
    rig = CreepRig(line, cfg, robot=ROBOT)
    assert rig.follower.start(rig.pose)[0]
    rig.run(10.0, until=lambda d: rig.pose.x > 1.0)
    rig.emergency_zone = (1.2, 40.0)
    rig.obstacles = block(rig.pose.x + 0.9, rig.pose.x + 1.0, -0.2, 0.2)  # a person ahead
    rig.run(3.0)
    messages = [d.report.message for d in rig.decisions[-50:]]
    assert any(m.startswith('EMERGENCY') for m in messages)
    assert not any(making(d) for d in rig.decisions)
    assert all(c.vx <= 1e-9 for c in rig.commands[-40:])  # held: no back-up either


def test_a_long_emergency_after_a_turn_forgets_the_turn():
    slide = replace(config().path_shift, emergency_slide=False)
    rig = rig_at_the_end(replace(config(on_emergency=True), path_shift=slide))
    rig.obstacles = np.zeros((0, 2))
    follower = rig.follower
    follower.make_room.wanted, follower.make_room.wanted_at = -math.pi / 2.0, 0.0
    rig.t = 1.0  # the turn was asked 1 s ago, beyond EMERGENCY_SEC
    rig.obstacles = wall()
    rig.emergency_zone = (5.0, 60.0)
    rig.tick()
    assert follower.make_room.wanted is None
    assert not follower.make_room.active


def test_after_a_straight_back_up_backtrack_never_drives_toward_the_wall():
    line = Route.from_points([RoutePoint(0.1 * i, 0.0, 0.0) for i in range(41)])
    cfg = config(max_distance=0.8)
    cfg = replace(cfg, backtrack=replace(cfg.backtrack, after_sec=2.0))
    rig = CreepRig(line, cfg, robot=ROBOT)
    assert rig.follower.start(rig.pose)[0]
    rig.run(5.0, until=lambda d: rig.pose.x > 0.3)  # a short trail: the back-up goes straight
    follower = rig.follower
    front = rig.pose.x + FP.front + 0.12
    rig.obstacles = block(front, front + 0.2, -1.5, 1.5)
    following = follower._following

    def corner(_inputs, pose):
        """A corner turning right onto the next leg (as CornerTurn reports it)."""
        follower.turn_wanted = -math.pi / 2.0 - pose.yaw
        return Command(0.0, 0.0, -0.5), 'turning onto the next leg'

    follower._following = corner
    rig.run(5.0, until=making)
    room = follower.make_room
    assert room.active and not room.on_trail
    rig.run(10.0, until=lambda d: not making(d))
    trail = follower.backtrack.trail
    if trail.poses:  # nothing of the trail is left ahead of the robot
        local = rig.pose.inverse().apply(np.array([[trail.poses[-1].x, trail.poses[-1].y]]))
        assert local[0, 0] <= 0.0
    follower._following = following
    rig.obstacles = block(front - 0.05, front + 0.2, -1.5, 1.5)  # it cannot get on: backtrack
    x, farthest = rig.pose.x, rig.pose.x
    for _ in range(300):
        rig.tick()
        farthest = max(farthest, rig.pose.x)
    assert any('backing up along the driven path' in d.report.message for d in rig.decisions)
    assert farthest <= x + 0.05  # backtrack never drove back toward the wall
    assert min(rig.gaps) > 0.0


def test_an_approach_with_a_tight_tolerance_reaches_its_goal_after_making_room():
    rig = rig_at_the_end(config(tolerance=0.05))
    rig.run(40.0, until=lambda d: d.report.state is S.GOAL_REACHED)
    assert rig.state is S.GOAL_REACHED, rig.decisions[-1].report.message
    assert any(making(d) for d in rig.decisions)
    assert min(rig.gaps) > 0.0


def test_the_attempts_count_anew_once_it_got_somewhere():
    rig = rig_at_the_end(config(attempts=1))
    rig.run(10.0, until=making)
    rig.run(10.0, until=lambda d: not making(d))
    room = rig.follower.make_room
    assert room.attempts == 1 and room.anchor is not None
    room.track(Pose2D(room.anchor.x - 0.3, 0.0, 0.0))
    assert room.attempts == 1  # within MOVED_M of where the back-up ended
    room.track(Pose2D(room.anchor.x + 0.6, 0.0, 0.0))
    assert room.attempts == 0


def test_a_pose_jump_ends_the_back_up():
    rig = CreepRig(route(), config(), robot=ROBOT)
    rig.pose = Pose2D(0.98, 0.0, 0.0)
    rig.obstacles = wall()
    assert rig.follower.start(rig.pose)[0]
    rig.run(10.0, until=making)
    rig.pose = Pose2D(rig.pose.x - 0.3, rig.pose.y, rig.pose.yaw)  # relocalized
    decision = rig.tick()
    assert 'the pose jumped' in decision.report.message
    assert not rig.follower.make_room.active


def test_at_a_real_corner_it_makes_room_then_turns_onto_the_next_leg():
    """CornerTurn (a side sector without data): it stops at the corner, backs up, turns."""
    points = [RoutePoint(0.1 * i, 0.0, 0.0) for i in range(21)]
    points += [RoutePoint(2.0, -0.1 * i, -math.pi / 2.0) for i in range(1, 21)]
    cfg = config(max_distance=0.8)
    cfg = replace(cfg, safety=replace(cfg.safety, human_speed=0.0))  # it drives close to it
    rig = CreepRig(Route.from_points(points), cfg, robot=ROBOT)
    rig.sectors, rig.unseen = 72, (55.0, 75.0)  # beside the front: turns only in place
    front = 2.0 + FP.front + 0.35
    rig.obstacles = block(front, front + 0.15, -0.5, 1.5)
    assert rig.follower.start(rig.pose)[0]
    rig.run(60.0, until=lambda d: d.report.state is S.GOAL_REACHED)
    assert rig.state is S.GOAL_REACHED, rig.decisions[-1].report.message
    assert any(making(d) for d in rig.decisions)
    assert min(rig.gaps) > 0.0


def test_a_detour_whose_turn_has_no_room_yet_is_planned_for_making_room():
    line = Route.from_points([RoutePoint(0.1 * i, 0.0, 0.0) for i in range(141)])
    pose = Pose2D(4.2, 0.0, 0.0)
    box = block(4.2 + FP.front + 0.12, 4.2 + FP.front + 0.4, -0.3, 0.3)  # a box just ahead
    local = pose.inverse().apply(box)
    corridor = PathShift(line, ROBOT, PathShiftConfig()).corridor
    planner = DetourPlanner(MotionGuard(ROBOT, FollowerConfig().safety), math.radians(5.0))
    run = (DetourConfig(), corridor, 0.0, pose.x, pose.y, pose, local, 1.5)
    assert planner.plan(*run) is None  # every turn toward a gap creeps into the box
    later = planner.plan(*run, room_first=True)
    assert later is not None and later.room_first
