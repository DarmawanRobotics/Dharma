"""Backing up a little before a turn in place with something near (make_room.pre_turn_*)."""

from __future__ import annotations

from dataclasses import replace
import math

from creep_rig import END, FP, MAKING, ROBOT, config, making, rig_at_the_end
import numpy as np
import pytest
from rig import S
from sim import block

from dharma_navigation.core.config.shift import PathShiftConfig
from dharma_navigation.core.follower.make_room import SWITCHED_OFF
from dharma_utils.math import Pose2D
from dharma_utils.robot import Limits, RobotProfile
from dharma_utils.safety import UnseenSpace

PIVOT = RobotProfile(footprint=FP, limits=Limits(max_vx=0.8, max_vy=0.4, max_wz=1.0))
LEGS = 'first (legs'
FIRST = {'pre_turn_distance': 0.1, 'pre_turn_near': 0.3}


def first(decision) -> bool:
    return LEGS in decision.report.message


def ahead(gap: float) -> np.ndarray:
    """A wall across, gap (m) ahead of the front edge at the end of the route."""
    return block(END + FP.front + gap, END + FP.front + gap + 0.1, -1.5, 1.5)


def rig_with(obstacles, robot=PIVOT, yaw=-math.pi / 2.0, **make_room):
    rig = rig_at_the_end(config(**make_room), robot=robot, yaw=yaw)
    rig.obstacles = obstacles
    return rig


def to_goal(rig, seconds: float = 30.0):
    rig.run(seconds, until=lambda d: d.report.state is S.GOAL_REACHED)
    assert rig.state is S.GOAL_REACHED, rig.decisions[-1].report.message
    return rig


def starts(rig, what=first) -> int:
    """Return how many back-ups that what() matches started."""
    flags = [what(d) for d in rig.decisions]
    return sum(1 for i, f in enumerate(flags) if f and (i == 0 or not flags[i - 1]))


def test_off_by_default_the_run_is_the_same():
    assert config().make_room.pre_turn_distance == 0.0
    runs = []
    for make_room in ({}, {'pre_turn_near': 0.6, 'pre_turn_min_deg': 5.0}):
        rig = to_goal(rig_with(ahead(0.15), robot=ROBOT, **make_room))
        runs.append([(c.vx, c.vy, c.wz) for c in rig.commands])
    assert runs[0] == runs[1]
    rig = to_goal(rig_with(ahead(0.15)))  # a pivot: nothing to make room for
    assert not any(making(d) for d in rig.decisions)


def test_in_open_space_it_turns_at_once():
    rig = to_goal(rig_with(ahead(1.0), **FIRST))  # nothing within pre_turn_near
    assert not any(making(d) for d in rig.decisions)
    assert all(c.vx >= -1e-9 for c in rig.commands)


@pytest.mark.parametrize(
    'obstacles',
    [
        ahead(0.15),  # a wall ahead: the turn fits, the legs may not
        block(END + 0.1, END + 0.3, -FP.half_width - 0.3, -FP.half_width - 0.2),  # beside
    ],
    ids=['ahead', 'beside'],
)
def test_something_near_backs_up_the_distance_first_then_turns(obstacles):
    rig = rig_with(obstacles, **FIRST)
    start = rig.run(10.0, until=first)
    assert first(start), start.report.message
    assert 'making room to turn -90 deg' in start.report.message
    x0 = rig.pose.x
    made = rig.run(10.0, until=lambda d: not making(d))
    assert made.report.message.startswith('made room: backed up 0.'), made.report.message
    assert '(before the turn)' in made.report.message
    assert x0 - rig.pose.x == pytest.approx(0.1, abs=0.02)
    to_goal(rig)
    assert starts(rig) == 1  # once at this place: no limit cycle
    assert rig.follower.make_room.attempts == 0  # not an attempt of a refused turn
    assert min(rig.gaps) > 0.0
    assert min(c.vx for c in rig.commands) >= -0.15 - 1e-9  # make_room.speed


def test_a_small_turn_never_backs_up_first():
    rig = to_goal(rig_with(ahead(0.15), yaw=-math.radians(20.0), **FIRST))
    assert not any(making(d) for d in rig.decisions)
    rig = to_goal(rig_with(ahead(0.15), yaw=-math.radians(40.0), **FIRST))
    assert starts(rig) == 1


def test_not_known_free_behind_it_turns_without_backing_up():
    behind = block(END - FP.rear - 0.25, END - FP.rear - 0.15, -1.0, 1.0)
    rig = to_goal(rig_with(np.vstack((ahead(0.15), behind)), **FIRST))
    assert not any(making(d) for d in rig.decisions)
    n = 360  # the known-free rule: unseen space right behind the body
    theta = -math.pi + (np.arange(n) + 0.5) * 2.0 * math.pi / n
    ranges = np.where(np.abs(theta) > math.radians(140.0), 0.05, 8.0)
    rig = rig_at_the_end(config(known_free=True, **FIRST), robot=PIVOT)
    rig.obstacles = ahead(0.15)
    rig.unknown = UnseenSpace.of(FP, -math.pi, 2.0 * math.pi / n, ranges, 8.0)
    to_goal(rig)
    assert not any(making(d) for d in rig.decisions)
    assert rig.follower.make_room.pre_at is not None  # asked once here


@pytest.mark.parametrize('robot', [PIVOT, ROBOT], ids=['pivot', 'creeping'])
def test_unseen_space_near_is_not_something_near(robot):
    """Open space, known-free rule on: the slab beside the body is never seen (S10), nor ahead."""
    n = 360
    theta = -math.pi + (np.arange(n) + 0.5) * 2.0 * math.pi / n
    beside = np.abs(np.abs(theta) - math.pi / 2.0) < math.radians(43.6)
    ranges = np.where(beside, 0.05, np.where(np.abs(theta) < math.radians(20.0), 0.5, 8.0))
    rig = rig_at_the_end(config(known_free=True, **FIRST), robot=robot)
    rig.obstacles = np.zeros((0, 2))
    rig.unknown = UnseenSpace.of(FP, -math.pi, 2.0 * math.pi / n, ranges, 8.0)
    rig.run(10.0, until=lambda d: first(d) or d.report.state is S.GOAL_REACHED)
    assert not any(first(d) for d in rig.decisions)


def test_switched_off_during_the_back_up_it_stops_at_once():
    rig = rig_with(ahead(0.15), **FIRST)
    rig.run(10.0, until=lambda d: first(d) and rig.follower.make_room.done > 0.03)
    follower = rig.follower
    cfg = follower.config
    follower.configure(replace(cfg, make_room=replace(cfg.make_room, enabled=False)))
    decision = rig.tick()
    assert decision.report.message == SWITCHED_OFF
    assert (decision.command.vx, decision.command.vy, decision.command.wz) == (0.0, 0.0, 0.0)
    room = follower.make_room
    assert not room.active and room.attempts == 0 and room.pre_at is None
    for _ in range(100):
        rig.tick()
        assert MAKING not in rig.decisions[-1].report.message
        assert rig.commands[-1].vx >= -1e-9  # no back-up left, none started again


def test_once_it_got_somewhere_it_may_back_up_first_again():
    rig = to_goal(rig_with(ahead(0.15), **FIRST))
    room = rig.follower.make_room
    here = room.pre_at
    assert here is not None
    room.track(Pose2D(here.x - 0.3, here.y, 0.0))
    assert room.pre_at is here  # within MOVED_M: still the same place
    room.track(Pose2D(here.x + 0.6, here.y, 0.0))
    assert room.pre_at is None


def test_with_the_turn_refused_too_it_backs_up_once_at_least_that_far():
    rig = rig_with(ahead(0.15), robot=ROBOT, pre_turn_distance=0.4, pre_turn_near=0.3)
    rig.run(10.0, until=making)
    room = rig.follower.make_room
    assert not room.pre and room.attempts == 1  # the refused turn's back-up
    assert room.distance >= 0.4 - 1e-9
    rig.run(10.0, until=lambda d: not making(d))
    assert room.pre_at.x == pytest.approx(rig.pose.x, abs=0.02)  # ended here: none first
    to_goal(rig, 40.0)
    assert starts(rig) == 0  # no second back-up before the same turn
    assert min(rig.gaps) > 0.0


def test_the_creeping_robot_backs_up_first_where_its_turn_fits():
    near = {'pre_turn_distance': 0.1, 'pre_turn_near': 0.6}
    rig = to_goal(rig_with(ahead(0.5), robot=ROBOT, yaw=math.pi / 2.0, **near))
    assert starts(rig) == 1
    assert rig.follower.make_room.attempts == 0
    assert min(rig.gaps) > 0.0


@pytest.mark.parametrize('on_emergency', [False, True])
def test_an_emergency_before_the_turn_holds_every_motion(on_emergency):
    """An emergency holds every motion: no back-up first (on_emergency: only a turn's creep)."""
    slide = PathShiftConfig(emergency_slide=False)
    cfg = config(on_emergency=on_emergency, **FIRST)
    rig = rig_at_the_end(replace(cfg, path_shift=slide), robot=PIVOT)
    rig.obstacles = ahead(0.15)
    rig.emergency_zone = (5.0, 60.0)  # something within the cone before the turn
    rig.run(3.0)
    assert all(d.report.message.startswith('EMERGENCY') for d in rig.decisions)
    assert not any(making(d) for d in rig.decisions)
    assert all(c.vx == 0.0 and c.vy == 0.0 and c.wz == 0.0 for c in rig.commands)
