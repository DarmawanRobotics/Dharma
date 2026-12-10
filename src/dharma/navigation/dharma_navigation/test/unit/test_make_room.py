"""Making room for a turn in place of a robot that creeps forward while it turns."""

from __future__ import annotations

from dataclasses import replace
import math

import numpy as np
import pytest
from rig import Rig, S
from sim import block, step

from dharma_navigation.core.avoidance import AvoidanceOut
from dharma_navigation.core.config.follower import ApproachConfig, FollowerConfig
from dharma_navigation.core.config.shift import MakeRoomConfig, PathShiftConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.state import Inputs, PoseInput, ScanInput
from dharma_navigation.core.path.route import Route
from dharma_utils.io import RoutePoint
from dharma_utils.math import Pose2D, angle_diff
from dharma_utils.robot import Footprint, Limits, RobotProfile
from dharma_utils.safety import MIN_TURN_RATE, KnownFreeConfig, UnseenSpace

FP = Footprint(front=0.4, rear=0.4, half_width=0.28)
CREEP = Limits(
    max_vx=0.8, max_vy=0.4, max_wz=1.0, max_accel=0.5, max_decel=0.6,
    turn_forward_left=0.13, turn_forward_right=0.18, turn_settle_time=0.7,
)  # fmt: skip
ROBOT = RobotProfile(footprint=FP, limits=CREEP)
END = 1.0  # the route ends here facing right (-90 deg)
WALL = END + FP.front + 0.15  # a wall across, 0.15 m ahead of the front edge at the end
MAKING = 'making room to turn'


def route(yaw: float = -math.pi / 2.0) -> Route:
    points = [RoutePoint(0.1 * i, 0.0, 0.0) for i in range(10)] + [RoutePoint(END, 0.0, yaw)]
    return Route.from_points(points)


def config(enabled=True, known_free=False, **make_room) -> FollowerConfig:
    return FollowerConfig(
        require_localization=False,
        approach=ApproachConfig(position_tolerance=0.2, yaw_tolerance_deg=5.0),
        make_room=MakeRoomConfig(enabled=enabled, **make_room),
        known_free=KnownFreeConfig(enabled=known_free),
    )


def wall() -> np.ndarray:
    return block(WALL, WALL + 0.1, -1.5, 1.5)


class CreepRig(Rig):
    """The rig with a robot that walks forward while it turns in place and settles after it."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.creep, self.settle, self.measured = 0.0, 0.0, Command()
        self.unknown = None  # UnseenSpace in the robot frame (known-free rule)
        self.gaps = []

    def scan(self) -> ScanInput:
        out = super().scan()
        return ScanInput(out.points, out.blocked, out.age, unknown=self.unknown)

    def inputs(self) -> Inputs:
        pose, avoidance = PoseInput(self.pose, self.pose_age), self.avoidance
        if self.emergency_zone is not None:
            avoidance = AvoidanceOut(emergency=self.frontal())
        return Inputs(self.t, self.dt, pose, self.scan(), avoidance, 0.0, self.measured)

    def tick(self, move: bool = True):
        decision = self.follower.tick(self.inputs())
        self.decisions.append(decision)
        c = decision.command or Command()
        self.commands.append(c)
        if abs(c.wz) > 0.01 and c.speed < 0.05:  # a turn in place: the legs walk it forward,
            share = min(1.0, abs(c.wz) / MIN_TURN_RATE)  # as fast as the model has it
            self.creep, self.settle = share * self.robot.limits.turn_forward(c.wz), 0.7
        elif self.settle > 0.0:
            self.settle -= self.dt  # it goes on after the turn, whatever is commanded
        else:
            self.creep = 0.0
        self.measured = Command(c.vx + self.creep, c.vy, c.wz)
        self.pose = step(self.pose, self.measured.vx, c.vy, c.wz, self.dt)
        self.gaps.append(self.gap())
        self.t += self.dt
        return decision

    def gap(self) -> float:
        """Return the distance (m) of the nearest obstacle from the footprint."""
        if not len(self.obstacles):
            return math.inf
        local = self.pose.inverse().apply(self.obstacles)
        ex = np.maximum(np.maximum(local[:, 0] - FP.front, -FP.rear - local[:, 0]), 0.0)
        ey = np.maximum(np.abs(local[:, 1]) - FP.half_width, 0.0)
        return float(np.min(np.hypot(ex, ey)))


def rig_at_the_end(cfg=None, robot=ROBOT, yaw=-math.pi / 2.0) -> CreepRig:
    rig = CreepRig(route(yaw), cfg or config(), robot=robot)
    rig.pose = Pose2D(END - 0.02, 0.0, 0.0)
    rig.obstacles = wall()
    assert rig.follower.start(rig.pose)[0]
    return rig


def making(decision) -> bool:
    return MAKING in decision.report.message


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
    rig = CreepRig(line, config(), robot=ROBOT)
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


def test_an_emergency_that_holds_the_turn_backs_it_up_instead():
    """S10: the emergency cone holds every motion; a turn it holds is made room for."""
    slide = PathShiftConfig(emergency_slide=False)
    for enabled in (True, False):
        cfg = replace(config(enabled), path_shift=slide)
        rig = CreepRig(route(), cfg, robot=ROBOT)
        rig.pose = Pose2D(END - 0.02, 0.0, 0.0)
        rig.obstacles = block(END + FP.front + 0.3, END + FP.front + 0.4, -1.5, 1.5)
        rig.emergency_zone = (0.68, 40.0)  # m from base_link: the creep carries it in
        assert rig.follower.start(rig.pose)[0]
        rig.run(20.0, until=lambda d: d.report.state is S.GOAL_REACHED)
        messages = [d.report.message for d in rig.decisions]
        assert any(m.startswith('EMERGENCY') for m in messages)
        assert min(rig.gaps) > 0.0
        if enabled:
            assert rig.state is S.GOAL_REACHED, messages[-1]
            assert any(MAKING in m for m in messages)
        else:
            assert rig.state is not S.GOAL_REACHED
            assert messages[-1].startswith('EMERGENCY')
