"""The retreat with someone following, switched off, the known-free rule, no vy, and the mux."""

from __future__ import annotations

from dataclasses import replace

from creep_rig import FP, ROBOT
import numpy as np
import pytest
from retreat_rig import (
    FRONT_RIGHT,
    START,
    Mux,
    config,
    ended,
    post,
    retreat_commands,
    retreating,
    rig_with,
    starts,
    unseen,
)
from rig import person

from dharma_control.core.field import FieldState
from dharma_navigation.core.follower.retreat import SWITCHED_OFF
from dharma_navigation.core.follower.supervisor import Problem

DIFF = replace(ROBOT, kinematics='diff', limits=replace(ROBOT.limits, max_vy=0.0))


def follow(rig, local, seconds: float):
    """Run with an obstacle that keeps at local (robot frame): someone following the robot."""
    for _ in range(int(seconds / rig.dt)):
        rig.obstacles = rig.pose.apply(person(*local, r=0.08, n=12))
        rig.tick()


def test_someone_following_gets_attempts_retreats_then_it_holds():
    rig = rig_with(post(*FRONT_RIGHT))
    follow(rig, FRONT_RIGHT, 20.0)
    assert starts(rig) == 2
    assert 'retreated 2 times here, no more retreats' in rig.decisions[-1].report.message
    assert all(c.vx == c.vy == c.wz == 0.0 for c in rig.commands[-60:])
    assert all(c.wz == 0.0 and c.vx <= 0.0 for c in rig.commands)


def test_the_attempts_count_anew_once_it_got_on_along_the_route():
    rig = rig_with(post(*FRONT_RIGHT), config(attempts=1))
    follow(rig, FRONT_RIGHT, 6.0)
    retreat = rig.follower.retreat
    assert starts(rig) == 1 and retreat.attempts == 1
    place = retreat.place
    rig.obstacles = np.zeros((0, 2))  # it walked off: the robot follows the route again
    rig.run(10.0, until=lambda d: retreat.attempts == 0)
    assert retreat.attempts == 0 and retreat.place is None
    assert rig.follower.tracker.progress.s > place + 0.5


def test_switched_off_mid_retreat_it_stops_at_once_and_forgets_it():
    cfg = config()
    rig = rig_with(post(*FRONT_RIGHT), cfg)
    rig.run(2.0, until=retreating)
    for _ in range(5):
        rig.tick()
    assert rig.commands[-1].speed > 0.05
    rig.follower.configure(replace(cfg, retreat=replace(cfg.retreat, enabled=False)))  # live
    decision = rig.tick()
    assert decision.report.message == SWITCHED_OFF
    assert decision.command.vx == decision.command.vy == decision.command.wz == 0.0
    retreat = rig.follower.retreat
    assert not retreat.active and retreat.attempts == 0 and retreat.held == 0.0
    rig.run(3.0)
    assert all(c.vx == c.vy == c.wz == 0.0 for c in rig.commands[-60:])
    emergency = f'{Problem.EMERGENCY.name}: {Problem.EMERGENCY.value}'
    assert rig.decisions[-1].report.message == emergency  # no retreat note: switched off


def test_unseen_space_behind_holds_it():
    rig = rig_with(post(*FRONT_RIGHT), config(known_free=True))
    rig.unknown = unseen(FP.rear + 0.2)  # not known free 0.2 m behind, in the whole rear half
    rig.run(4.0)
    assert not any(retreating(d) for d in rig.decisions)
    assert all(c.vx == c.vy == 0.0 for c in rig.commands)
    assert 'no retreat: nothing known free' in rig.decisions[-1].report.message


def test_known_free_behind_it_retreats_slower_than_unseen_speed():
    cfg = config(known_free=True, speed=0.3)
    cfg = replace(cfg, known_free=replace(cfg.known_free, unseen_speed=0.12))
    rig = rig_with(post(*FRONT_RIGHT), cfg)
    rig.unknown = unseen(4.0)  # far away
    rig.run(8.0, until=ended)
    assert ended(rig.decisions[-1]), rig.decisions[-1].report.message
    assert max(c.speed for c in retreat_commands(rig)) <= 0.12 + 1e-9


def test_without_fresh_safety_unseen_it_neither_starts_nor_goes_on():
    rig = rig_with(post(*FRONT_RIGHT), config(known_free=True))
    rig.unknown, rig.unknown_lost = unseen(4.0), True
    rig.run(3.0)
    assert not any(retreating(d) for d in rig.decisions)
    assert 'no retreat: the known-free rule is inactive' in rig.decisions[-1].report.message
    rig.unknown_lost = False
    rig.run(2.0, until=retreating)
    for _ in range(4):
        rig.tick()
    rig.unknown_lost = True  # stale while it retreats: it holds where it is
    x = rig.pose.x
    rig.run(1.0)
    assert 'waiting: the known-free rule is inactive' in rig.decisions[-1].report.message
    assert all(c.vx == c.vy == 0.0 for c in rig.commands[-15:])
    assert rig.pose.x == pytest.approx(x, abs=0.01)


def test_without_vy_it_backs_straight_only():
    rig = rig_with(post(*FRONT_RIGHT), robot=DIFF, controller='pure_pursuit')
    rig.run(8.0, until=ended)
    assert ended(rig.decisions[-1]), rig.decisions[-1].report.message
    assert 'straight back' in rig.decisions[-1].report.message
    assert all(c.vy == 0.0 and c.wz == 0.0 and c.vx < 0.0 for c in retreat_commands(rig))
    assert rig.pose.y == START.y


def test_a_pause_ends_the_retreat():
    rig = rig_with(post(*FRONT_RIGHT))
    rig.run(2.0, until=retreating)
    rig.follower.pause()
    rig.run(1.0)
    assert rig.follower.resume()[0]
    decision = rig.tick()
    assert 'retreat interrupted' in decision.report.message
    assert not rig.follower.retreat.active


def test_making_room_on_an_emergency_goes_first_and_never_both():
    cfg = config()
    cfg = replace(cfg, make_room=replace(cfg.make_room, enabled=True, on_emergency=True))
    rig = rig_with(post(*FRONT_RIGHT), cfg)
    room = rig.follower.make_room
    room.wanted, room.wanted_at = -1.5, 0.0  # a turn in place asked just now: its creep
    both, made = False, False
    for _ in range(200):
        rig.tick()
        made = made or rig.follower.make_room.active
        both = both or (rig.follower.make_room.active and rig.follower.retreat.active)
    assert made and not both


def test_the_mux_lets_the_retreat_through_and_stops_it_for_someone_behind():
    mux = Mux()
    rig = rig_with(post(*FRONT_RIGHT))
    rig.run(2.0, until=retreating)
    for _ in range(10):
        decision = rig.tick()
        out = mux.limit(rig, decision.command)
        assert out.state is FieldState.CLEAR, out  # what is ahead never stops it
        assert (out.command.vx, out.command.vy, out.command.wz) == (
            decision.command.vx,
            decision.command.vy,
            0.0,
        )
    moving = rig.commands[-1]
    rig.obstacles = np.vstack((rig.obstacles, post(-FP.rear - 0.1, 0.35, rig.pose)))  # rear-left
    out = mux.limit(rig, moving)
    assert out.state is FieldState.STOP and out.command.speed == 0.0
    decision = rig.tick()  # the follower holds too
    assert 'is not known free' in decision.report.message
    assert decision.command.speed == 0.0
