"""Backing away from what holds an EMERGENCY (retreat.*): when, where to, how far."""

from __future__ import annotations

import math

from creep_rig import FP
import numpy as np
import pytest
from retreat_rig import (
    AHEAD,
    FRONT_LEFT,
    FRONT_RIGHT,
    START,
    config,
    direction_deg,
    ended,
    post,
    retreat_commands,
    retreating,
    rig_with,
    starts,
)
from sim import block

from dharma_navigation.core.config.follower import FollowerConfig


def test_off_by_default_an_emergency_holds_every_motion_as_before():
    assert not FollowerConfig().retreat.enabled
    runs = []
    for cfg in (config(enabled=False), config(False, after_sec=0.2, distance=0.6)):
        rig = rig_with(post(*FRONT_RIGHT), cfg)
        rig.run(6.0)
        runs.append([(c.vx, c.vy, c.wz) for c in rig.commands])
        assert all(c == (0.0, 0.0, 0.0) for c in runs[-1])
        assert rig.pose == START
        messages = {d.report.message for d in rig.decisions}
        assert messages == {'EMERGENCY: obstacle in the emergency cone'}, messages
    assert runs[0] == runs[1]


def test_someone_passing_in_less_than_after_sec_makes_no_motion():
    rig = rig_with(post(*FRONT_RIGHT))
    rig.run(0.8)  # seen 0.8 s (after_sec 1.0), then gone; the release hold does not count
    assert any('retreat in 0.' in d.report.message for d in rig.decisions)
    rig.obstacles = np.zeros((0, 2))
    rig.run(1.5)
    assert not any(retreating(d) for d in rig.decisions)
    assert all(c.vx >= 0.0 for c in rig.commands)
    assert rig.pose.x >= START.x


@pytest.mark.parametrize(('where', 'side'), [(FRONT_RIGHT, 1.0), (FRONT_LEFT, -1.0)])
def test_it_backs_away_diagonally_from_the_side_of_the_obstacle_without_turning(where, side):
    rig = rig_with(post(*where))
    rig.run(0.9)
    assert not any(retreating(d) for d in rig.decisions)  # after_sec first
    rig.run(1.0, until=retreating)
    assert retreating(rig.decisions[-1])
    label = 'rear-left 60 deg' if side > 0.0 else 'rear-right 60 deg'
    assert label in rig.decisions[-1].report.message
    assert '(attempt 1/2)' in rig.decisions[-1].report.message
    rig.run(6.0, until=ended)
    assert ended(rig.decisions[-1]), rig.decisions[-1].report.message
    commands = retreat_commands(rig)
    assert len(commands) > 10
    assert all(c.wz == 0.0 for c in commands)  # never a yaw: the S10 creeps forward on one
    assert all(c.vx <= 0.0 for c in commands)  # never forward
    assert all(c.vy * side >= 0.0 for c in commands)  # away from the obstacle
    assert rig.pose.yaw == START.yaw
    assert direction_deg(START, rig.pose) == pytest.approx(60.0 * side, abs=2.0)
    assert math.hypot(rig.pose.x - START.x, rig.pose.y - START.y) == pytest.approx(0.3, abs=0.02)


def test_dead_ahead_it_backs_straight_away():
    rig = rig_with(post(*AHEAD))
    rig.run(8.0, until=ended)
    assert ended(rig.decisions[-1]), rig.decisions[-1].report.message
    assert 'straight back' in rig.decisions[-1].report.message
    assert all(abs(c.vy) < 1e-9 and c.wz == 0.0 for c in retreat_commands(rig))
    assert START.x - rig.pose.x == pytest.approx(0.3, abs=0.02)


def test_dead_ahead_with_straight_back_taken_it_takes_the_freer_diagonal():
    behind = post(-FP.rear - 0.6, 0.0)  # straight back: 0.3 m and the stop margin do not fit
    rear_right = block(START.x - 1.5, START.x - FP.rear - 0.2, -1.0, -0.6)  # less room there
    rig = rig_with(np.vstack((post(*AHEAD), behind, rear_right)))
    rig.run(8.0, until=ended)
    assert ended(rig.decisions[-1]), rig.decisions[-1].report.message
    assert 'rear-left 45 deg' in rig.decisions[-1].report.message  # the closest with room
    assert direction_deg(START, rig.pose) == pytest.approx(45.0, abs=2.0)
    assert all(c.vx <= 0.0 and c.wz == 0.0 for c in retreat_commands(rig))


def test_with_the_left_taken_it_retreats_into_the_room_it_has():
    left = block(START.x - 1.5, START.x + 0.2, FP.half_width + 0.1, FP.half_width + 0.3)
    rig = rig_with(np.vstack((post(*FRONT_RIGHT), left)))  # a wall along the left side
    rig.run(8.0, until=ended)
    assert ended(rig.decisions[-1]), rig.decisions[-1].report.message
    assert all(c.vy <= 1e-9 and c.vx <= 0.0 for c in retreat_commands(rig))  # never into it


def test_with_no_room_behind_it_holds_and_says_why():
    wall = block(START.x - FP.rear - 0.35, START.x - FP.rear - 0.25, -2.0, 2.0)
    rig = rig_with(np.vstack((post(*FRONT_RIGHT), wall)))
    rig.run(4.0)
    assert not any(retreating(d) for d in rig.decisions)
    assert all(c.vx == c.vy == c.wz == 0.0 for c in rig.commands)
    assert 'no retreat: nothing known free 0.30 m behind' in rig.decisions[-1].report.message


def test_it_ends_on_its_distance_not_when_the_obstacle_vanishes():
    rig = rig_with(post(*FRONT_RIGHT))
    rig.run(2.0, until=retreating)
    for _ in range(3):
        rig.tick()
    rig.obstacles = np.zeros((0, 2))  # it went into the self-filter band, or walked off
    rig.run(6.0, until=lambda d: not retreating(d))
    assert ended(rig.decisions[-1]), rig.decisions[-1].report.message
    assert rig.follower.retreat.done >= 0.29


def test_it_holds_when_something_steps_in_behind_and_goes_on_once_it_is_gone():
    rig = rig_with(post(*FRONT_RIGHT))
    rig.run(2.0, until=retreating)
    for _ in range(4):
        rig.tick()
    at = rig.pose
    rig.obstacles = np.vstack((rig.obstacles, post(-FP.rear - 0.3, 0.3, at)))  # behind-left
    rig.run(1.0)
    message = rig.decisions[-1].report.message
    assert 'waiting: the space rear-left 60 deg is not known free' in message, message
    assert all(c.vx == c.vy == 0.0 for c in rig.commands[-10:])
    assert rig.follower.retreat.active
    rig.obstacles = post(*FRONT_RIGHT)
    rig.run(6.0, until=ended)
    assert ended(rig.decisions[-1]), rig.decisions[-1].report.message


def test_a_retreat_that_cannot_finish_times_out():
    rig = rig_with(post(*FRONT_RIGHT), config(timeout_sec=1.0))
    rig.run(2.0, until=retreating)
    rig.obstacles = np.vstack((rig.obstacles, post(-FP.rear - 0.3, 0.3, rig.pose)))
    rig.run(3.0, until=lambda d: not retreating(d) and 'waiting' not in d.report.message)
    assert 'retreat: timeout after' in rig.decisions[-1].report.message
    assert not rig.follower.retreat.active
    assert starts(rig) == 1
