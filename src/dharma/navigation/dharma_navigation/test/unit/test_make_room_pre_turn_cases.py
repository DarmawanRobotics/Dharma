"""The back-up before a turn in place where it must not happen, or must stop (review cases)."""

from __future__ import annotations

from dataclasses import replace
import math

from creep_rig import END, FP, CreepRig, config, making, rig_at_the_end
import numpy as np
import pytest
from rig import S
from sim import block
from test_make_room_pre_turn import FIRST, PIVOT, ahead, first, rig_with, starts, to_goal

from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.make_room import FIRST_OFF
from dharma_navigation.core.path.route import Route
from dharma_utils.io import RoutePoint


@pytest.mark.parametrize(
    ('gap', 'yaw', 'seed', 'tolerance'),
    [(0.2, -45.0, 1, 0.5), (0.1, 45.0, 3, 0.5), (0.25, -45.0, 1, 0.2)],
)
def test_beside_a_creeping_robot_it_turns_at_once(gap, yaw, seed, tolerance):
    """Backing up straight brings something beside into the front corner's sweep: none first."""
    cfg = config(tolerance=tolerance, max_distance=0.7, **FIRST)
    rig = rig_at_the_end(cfg, yaw=math.radians(yaw), share=None, seed=seed, bias=0.05)
    s = math.copysign(1.0, yaw)
    y = sorted((s * (FP.half_width + gap), s * (FP.half_width + gap + 0.1)))
    rig.obstacles = block(END - 0.3, END + 0.2, *y)
    to_goal(rig, 60.0)
    assert starts(rig) == 0


def test_at_a_goal_it_stays_within_the_position_reached():
    """The default approach.position_tolerance (0.05): back up no further than keeps it reached."""
    for gap in (0.05, 0.15, 0.25):
        rig = rig_at_the_end(config(tolerance=0.05, **FIRST), robot=PIVOT)
        rig.obstacles = ahead(gap)
        to_goal(rig, 40.0)
        moved = [d.report.message for d in rig.decisions if 'made room' in d.report.message]
        assert all(float(m.split()[4]) <= 0.1 - 0.02 + 0.01 for m in moved), moved


def test_after_a_long_refused_back_up_none_first():
    """A refused back-up beyond MOVED_M, something still near: one back-up, not two."""
    rig = rig_at_the_end(config(max_distance=0.7, **FIRST))
    wall = block(END + FP.front + 0.05, END + FP.front + 0.15, -1.5, 1.5)
    post = block(END - 0.9, END + 0.2, FP.half_width + 0.25, FP.half_width + 0.35)
    rig.obstacles = np.vstack((wall, post))
    room = rig.follower.make_room
    rig.run(10.0, until=making)
    assert not room.pre and room.distance > 0.5
    rig.run(10.0, until=lambda d: not making(d))
    rig.run(5.0, until=first)
    assert starts(rig) == 0


def test_pre_turn_distance_set_to_zero_stops_the_back_up_first():
    rig = rig_with(ahead(0.15), **FIRST)
    rig.run(10.0, until=lambda d: first(d) and rig.follower.make_room.done > 0.03)
    follower = rig.follower
    cfg = follower.config
    follower.configure(replace(cfg, make_room=replace(cfg.make_room, pre_turn_distance=0.0)))
    decision = rig.tick()
    assert decision.report.message == FIRST_OFF
    assert (decision.command.vx, decision.command.vy, decision.command.wz) == (0.0, 0.0, 0.0)
    assert not follower.make_room.active
    to_goal(rig)
    assert starts(rig) == 1


def test_an_emergency_that_holds_only_the_forward_motion_holds_the_back_up_first():
    """path_shift.emergency_slide (the default), a corner turn in place while FOLLOWING."""
    line = Route.from_points([RoutePoint(0.1 * i, 0.0, 0.0) for i in range(41)])
    rig = CreepRig(line, config(**FIRST), robot=PIVOT)
    assert rig.follower.start(rig.pose)[0]
    rig.run(5.0, until=lambda d: rig.pose.x > 0.3)
    front = rig.pose.x + FP.front + 0.12
    rig.obstacles = block(front, front + 0.2, -1.5, 1.5)
    rig.emergency_zone = (1.0, 60.0)
    follower = rig.follower

    def corner(_inputs, pose):
        follower.turn_wanted = -math.pi / 2.0 - pose.yaw
        return Command(0.0, 0.0, -0.5), 'turning onto the next leg'

    follower._following = corner
    for _ in range(40):
        decision = rig.tick()
        assert rig.inputs().avoidance.emergency
        assert decision.report.message.startswith('EMERGENCY'), decision.report.message
        assert rig.commands[-1].vx >= -1e-9
    assert not follower.make_room.active


def test_someone_stepping_in_during_the_turn_is_not_backed_away_from():
    """make_room.on_emergency, a pivot: the model lets the turn go, so nothing to make room for."""
    slide = replace(config().path_shift, emergency_slide=False)
    cfg = replace(config(on_emergency=True, **FIRST), path_shift=slide)
    rig = rig_at_the_end(cfg, robot=PIVOT)
    rig.obstacles = np.zeros((0, 2))  # open space: it turns at once
    rig.run(3.0, until=lambda d: abs(rig.commands[-1].wz) > 0.05)
    assert rig.follower.make_room.turning
    x = rig.pose.x
    rig.obstacles = block(x + FP.front + 0.1, x + FP.front + 0.2, -0.3, 0.3)
    rig.emergency_zone = (1.0, 360.0)
    for _ in range(30):
        rig.tick()
        assert rig.commands[-1].vx >= -1e-9
    assert not rig.follower.make_room.active
    assert rig.state is not S.GOAL_REACHED
