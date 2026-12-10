"""The retreat's own guards: the known-free rule, the wait, creep, a yaw, a replan, backtrack."""

from __future__ import annotations

from dataclasses import replace
import math

from creep_rig import FP, ROBOT, CreepRig
import numpy as np
import pytest
from retreat_rig import (
    FRONT_RIGHT,
    LINE,
    ZONE,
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
from sim import step

from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.retreat import RULE_OFF
from dharma_navigation.core.path.route import Route
from dharma_utils.io import RoutePoint
from dharma_utils.math import Pose2D


def follow(rig, local, seconds: float):
    """Run with an obstacle that keeps at local (robot frame): someone following the robot."""
    for _ in range(int(seconds / rig.dt)):
        rig.obstacles = rig.pose.apply(person(*local, r=0.08, n=12))
        rig.tick()


def off_back(command) -> float:
    """Return how far (deg, +: left) a command's translation is from straight back."""
    return math.degrees(math.atan2(command.vy, -command.vx))


def creeping_tick(rig, creep: float):
    """Tick a body that walks creep (m/s) forward whenever it slides (|vy| > 0.05)."""
    decision = rig.follower.tick(rig.inputs())
    rig.decisions.append(decision)
    c = decision.command or Command()
    rig.commands.append(c)
    rig.measured = Command(c.vx + (creep if abs(c.vy) > 0.05 else 0.0), c.vy, c.wz)
    rig.pose = step(rig.pose, rig.measured.vx, rig.measured.vy, c.wz, rig.dt)
    rig.t += rig.dt
    return decision


@pytest.mark.parametrize('fed', [False, True])
def test_without_the_known_free_rule_it_never_retreats(fed):
    rig = rig_with(post(*FRONT_RIGHT), config(known_free=False))
    if not fed:  # the node: the rule off, no unseen space; fed: the follower checks the rule too
        rig.unknown = None
    rig.run(4.0)
    assert not any(retreating(d) for d in rig.decisions)
    assert all(c.vx == c.vy == c.wz == 0.0 for c in rig.commands)
    message = rig.decisions[-1].report.message
    assert f'no retreat: {RULE_OFF}' in message, message
    assert not any('retreat in' in d.report.message for d in rig.decisions)  # no promise


def test_a_pause_starts_the_wait_over():
    rig = rig_with(post(*FRONT_RIGHT))
    rig.run(0.9)
    rig.follower.pause()
    rig.obstacles = np.zeros((0, 2))
    rig.run(5.0)
    assert rig.follower.resume()[0]
    rig.obstacles = post(*FRONT_RIGHT)  # someone steps in right after the resume
    first = len(rig.decisions)
    rig.run(0.9)
    assert not any(retreating(d) for d in rig.decisions[first:])  # after_sec of its own
    rig.run(1.0, until=retreating)
    assert retreating(rig.decisions[-1])


@pytest.mark.parametrize('every', [20, 5])
def test_a_flicker_of_the_emergency_flag_does_not_start_the_wait_over(every):
    rig = rig_with(post(*FRONT_RIGHT))
    seen, ticks = rig.frontal, iter(range(10**6))
    rig.frontal = lambda: seen() and next(ticks) % every != every - 1  # one tick dropped
    rig.run(1.5, until=retreating)
    assert retreating(rig.decisions[-1])


def test_a_gap_longer_than_the_grace_starts_the_wait_over():
    rig = rig_with(post(*FRONT_RIGHT))
    rig.run(0.8)
    rig.obstacles = np.zeros((0, 2))
    rig.run(0.5)  # gone 0.5 s: someone passing, then someone else
    rig.obstacles = post(*FRONT_RIGHT)
    first = len(rig.decisions)
    rig.run(0.9)
    assert not any(retreating(d) for d in rig.decisions[first:])


@pytest.mark.parametrize('creep', [0.08, 0.04])
def test_a_body_that_creeps_forward_while_it_slides_is_held_on_its_line(creep):
    cfg = config()
    cfg = replace(cfg, safety=replace(cfg.safety, check_measured=True, measured_deadband=0.05))
    rig = rig_with(post(*FRONT_RIGHT), cfg)
    rig.run(2.0, until=retreating)
    start = rig.pose
    for _ in range(200):
        decision = creeping_tick(rig, creep)
        local = start.inverse().apply(np.array([[rig.pose.x, rig.pose.y]]))[0]
        assert local[0] <= 0.005  # never forward
        if not retreating(decision):
            break
    assert ended(decision), decision.report.message
    local = start.inverse().apply(np.array([[rig.pose.x, rig.pose.y]]))[0]
    assert math.degrees(math.atan2(local[1], -local[0])) == pytest.approx(60.0, abs=5.0)
    assert all(c.wz == 0.0 and abs(off_back(c)) <= 60.0 + 1e-6 for c in retreat_commands(rig))


def test_a_creep_it_cannot_hold_ends_the_retreat():
    cfg = config()
    cfg = replace(cfg, safety=replace(cfg.safety, check_measured=True, measured_deadband=0.05))
    rig = rig_with(post(*FRONT_RIGHT), cfg)
    rig.run(2.0, until=retreating)
    start = rig.pose
    for _ in range(200):
        decision = creeping_tick(rig, 0.2)
        if not retreating(decision):
            break
    assert 'stopped' in decision.report.message and 'crept' in decision.report.message
    local = start.inverse().apply(np.array([[rig.pose.x, rig.pose.y]]))[0]
    assert local[0] < 0.03 and math.hypot(*local) < 0.12


def test_a_guard_cut_keeps_its_direction():
    rig = rig_with(post(*FRONT_RIGHT))
    rig.run(2.0, until=retreating)
    for _ in range(8):
        rig.tick()
    rig.obstacles = np.vstack((rig.obstacles, post(-FP.rear - 0.3, 0.0, rig.pose)))  # behind
    rig.run(1.0)
    moving = [c for c in retreat_commands(rig) if c.speed > 1e-6]
    assert moving and all(off_back(c) == pytest.approx(60.0, abs=1e-6) for c in moving)


def test_a_yaw_that_swings_its_line_past_max_angle_ends_it():
    rig = rig_with(post(*FRONT_RIGHT))
    rig.run(2.0, until=retreating)
    for _ in range(3):
        rig.tick()
    p = rig.pose
    rig.pose = Pose2D(p.x, p.y, p.yaw + math.radians(25.0))  # relocalized: the yaw only
    decision = rig.tick()
    assert 'the heading turned' in decision.report.message
    assert decision.command.speed == 0.0 and not rig.follower.retreat.active


def test_a_replan_does_not_give_someone_following_new_attempts():
    rig = rig_with(post(*FRONT_RIGHT))
    follow(rig, FRONT_RIGHT, 10.0)
    assert starts(rig) == 2
    for _ in range(3):  # the planner replans (BLOCKED): a new route while running
        assert rig.follower.set_route(LINE, rig.pose)[0]
        follow(rig, FRONT_RIGHT, 5.0)
    assert starts(rig) == 2
    assert 'retreated 2 times here, no more retreats' in rig.decisions[-1].report.message
    assert not any('retreat in' in d.report.message for d in rig.decisions[-50:])


def test_a_new_route_elsewhere_counts_the_attempts_anew():
    rig = rig_with(post(*FRONT_RIGHT), config(attempts=1))
    follow(rig, FRONT_RIGHT, 6.0)
    assert rig.follower.retreat.attempts == 1
    away = Route.from_points([RoutePoint(0.1 * i, 3.0, 0.0) for i in range(41)])
    rig.follower.set_route(away, rig.pose)  # 3 m to the side: beyond its join reach
    assert rig.follower.retreat.attempts == 0


def test_after_a_diagonal_retreat_backtrack_backs_straight_back():
    cfg = config(attempts=1)
    cfg = replace(cfg, backtrack=replace(cfg.backtrack, after_sec=3.0))
    rig = CreepRig(LINE, cfg, robot=ROBOT, controller='holonomic')
    rig.pose, rig.obstacles, rig.emergency_zone = Pose2D(0.2, 0.0, 0.0), np.zeros((0, 2)), ZONE
    rig.unknown = unseen(8.0)
    assert rig.follower.start(rig.pose)[0]
    rig.run(10.0, until=lambda d: rig.pose.x >= 1.2)  # the route driven: a trail behind
    x = rig.pose.x
    follow(rig, FRONT_RIGHT, 12.0)
    assert starts(rig) == 1
    backing = [
        (d, c)
        for d, c in zip(rig.decisions, rig.commands)
        if 'backing up along the driven path' in d.report.message and c.speed > 0.03
    ]
    assert backing, rig.decisions[-1].report.message
    assert all(abs(off_back(c)) < 10.0 for _, c in backing)
    assert not any('rear blocked after 0.00' in d.report.message for d in rig.decisions)
    assert x - rig.pose.x > 0.5
