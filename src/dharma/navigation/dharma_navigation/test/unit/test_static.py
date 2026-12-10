"""The static rule: the scan split by perception/safety_moving and the guard's static margins."""

from __future__ import annotations

import math

import numpy as np
import pytest
from sim import line

from dharma_navigation.core.config.follower import FollowerConfig, SafetyConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.guard import MotionGuard
from dharma_navigation.core.follower.state import ScanInput
from dharma_navigation.core.scan import SectorScanData, StaticView
from dharma_navigation.utils.safety_inputs import PAIR_WAIT_SEC, Received, StaticPairs
from dharma_utils.robot import Footprint, Limits, RobotProfile
from dharma_utils.safety import separation_speed

ROBOT = RobotProfile(
    footprint=Footprint(front=0.4, rear=0.4, half_width=0.28),
    limits=Limits(max_vx=1.5, max_vy=0.4, max_decel=0.5, reaction_time=0.5),
)
INC = 2.0 * math.pi / 8.0
FREE = 8.0


def scan_of(ranges, angle_min=-math.pi, inc=INC, range_max=FREE) -> SectorScanData:
    return SectorScanData.of(angle_min, inc, range_max, ranges)


def norms(points) -> list[float]:
    return sorted(np.round(np.hypot(points[:, 0], points[:, 1]), 6).tolist())


def guard(static=True, **safety) -> MotionGuard:
    return MotionGuard(ROBOT, SafetyConfig(static_enabled=static, **safety))


def split_scan(static=(), moving=()) -> ScanInput:
    """A point scan: static and moving obstacle points (robot frame) and their split."""
    static = np.asarray(static, dtype=float).reshape(-1, 2)
    moving = np.asarray(moving, dtype=float).reshape(-1, 2)
    points = np.vstack((moving, static))
    return ScanInput(points, False, 0.0, still=StaticView.of_points(static, moving))


def plain(scan: ScanInput) -> ScanInput:
    return ScanInput(scan.points, False, 0.0)


# the split -----------------------------------------------------------------------------------


def test_a_sector_nearer_than_its_moving_range_is_static():
    """A static obstacle at the scan range, the moving one behind it kept; the rest as it was."""
    nan = math.nan
    ranges = [1.0, 2.0, FREE, nan, 0.5, 3.0, 4.0, 4.0]
    moving = [1.0, 3.0, FREE, nan, math.inf, 3.0, nan, 4.0005]
    view = scan_of(ranges).static_view(scan_of(moving))
    assert norms(view.centres) == [0.5, 2.0]
    assert norms(view.moving_centres) == [1.0, 3.0, 3.0, 4.0, 4.0]  # behind the 2.0 one too
    assert len(view.points) == 3 * len(view.centres)  # with both sector edges


def test_a_moving_scan_that_does_not_match_splits_nothing():
    ranges = [1.0] * 8
    assert scan_of(ranges).static_view(scan_of([2.0] * 7, inc=2.0 * math.pi / 7.0)) is None
    assert scan_of(ranges).static_view(scan_of([2.0] * 8, angle_min=0.0)) is None
    assert scan_of(ranges).static_view(scan_of([2.0] * 8, range_max=5.0)) is None
    assert scan_of(ranges).static_view(scan_of([2.0] * 8)).any_static


def test_without_a_split_the_moving_scan_is_the_scan_itself():
    scan = ScanInput(np.array([[1.0, 0.0]]), False, 0.0)
    assert scan.moving is scan and len(scan.static_points) == 0


# the guard -----------------------------------------------------------------------------------


def test_a_static_obstacle_ahead_has_no_person_allowance():
    wall = line(1.4, 1.4, 0.0)  # one point 1.0 m ahead of the front edge
    command = Command(1.5)
    moving = guard(static_slow_distance=0.0).scan_limit(command, split_scan(moving=wall))
    still = guard(static_slow_distance=0.0).scan_limit(command, split_scan(static=wall))
    lim, cfg = ROBOT.limits, SafetyConfig()
    room = 1.0 - cfg.stop_margin
    assert moving.command.vx == pytest.approx(
        separation_speed(room, lim.max_decel, lim.reaction_time, cfg.human_speed)
    )
    assert still.command.vx == pytest.approx(
        separation_speed(room, lim.max_decel, lim.reaction_time, 0.0)
    )
    assert still.command.vx > moving.command.vx + 0.1


def test_static_walls_beside_keep_the_static_lateral_margin():
    """Walls 0.07 m beside the body: within lateral_margin (0.10), beyond the static 0.06."""
    w = ROBOT.footprint.half_width + 0.07
    walls = np.vstack((line(-2.0, 4.0, w), line(-2.0, 4.0, -w)))
    command = Command(0.5)
    assert guard().scan_limit(command, split_scan(moving=walls)).stalled
    out = guard(static_slow_distance=0.0).scan_limit(command, split_scan(static=walls))
    assert out.command == command and not out.stalled


def test_the_speed_is_capped_near_static_obstacles():
    """A static obstacle within static_slow_distance (0.5 m) of the body: static_slow_speed."""
    cfg = SafetyConfig()
    near = split_scan(static=[(0.0, -(0.28 + 0.45))])  # 0.45 m beside the body
    far = split_scan(static=[(0.0, -(0.28 + 0.55))])
    command = Command(0.8, 0.0, 0.0)
    assert guard().scan_limit(command, near).command.vx == pytest.approx(cfg.static_slow_speed)
    assert guard().scan_limit(command, far).command == command
    diagonal = guard().scan_limit(Command(0.6, 0.3), near).command
    assert math.hypot(diagonal.vx, diagonal.vy) == pytest.approx(cfg.static_slow_speed)
    assert diagonal.vy / diagonal.vx == pytest.approx(0.5)  # the direction is kept


COMMANDS = [
    Command(0.6),
    Command(0.3, 0.2),
    Command(-0.2),
    Command(0.0, -0.3),
    Command(0.2, 0, 0.5),
]


@pytest.mark.parametrize('command', COMMANDS)
def test_moving_obstacles_keep_todays_rules(command):
    """Every obstacle moving (or the rule off): the guard decides as without the split."""
    people = np.vstack((line(0.9, 1.4, 0.2), line(-0.3, 0.3, -0.36), line(-1.0, -0.6, 0.1)))
    moving = split_scan(moving=people)
    today = guard(static=False).scan_limit(command, plain(moving))
    assert guard().scan_limit(command, moving) == today
    off = split_scan(static=people)  # all known static, the rule off
    assert guard(static=False).scan_limit(command, off) == today


def test_a_turn_keeps_todays_room_to_static_obstacles():
    walls = np.vstack((line(-1.0, 1.0, 0.34), line(-1.0, 1.0, -0.34)))
    turn = Command(0.0, 0.0, 0.8)
    today = guard(static=False).scan_limit(turn, plain(split_scan(moving=walls)))
    assert guard().scan_limit(turn, split_scan(static=walls)).command.wz == today.command.wz


def test_the_measured_creep_toward_a_static_wall_has_no_person_allowance():
    """safety.check_measured: a slide that creeps forward toward a static wall 0.35 m ahead."""
    wall = line(-1.0, 1.0, 0.0)[:, ::-1] + [0.4 + 0.35, 0.0]  # across, 0.35 m ahead
    slide, creep = Command(0.0, 0.2), Command(0.08, 0.2)  # 8 cm/s forward beyond the command
    cfg = {'check_measured': True, 'static_slow_distance': 0.0}
    out = guard(**cfg).scan_limit(slide, split_scan(static=wall), creep)
    assert out.command == slide
    held = guard(static=False, **cfg).scan_limit(slide, plain(split_scan(moving=wall)), creep)
    assert held.command.vy == 0.0 and held.stalled


def test_static_margins_above_the_moving_ones_are_refused_when_enabled():
    assert SafetyConfig(static_enabled=True, static_lateral_margin=0.12).validate()
    assert SafetyConfig(static_enabled=True, static_pass_margin=0.2).validate()
    assert not SafetyConfig(static_lateral_margin=0.12, static_pass_margin=0.2).validate()
    assert not FollowerConfig(safety=SafetyConfig(static_enabled=True)).validate()


# pairing the topics --------------------------------------------------------------------------


def received(key, at, ranges=(1.0,) * 8) -> Received:
    data = scan_of(list(ranges))
    view = data.view(ROBOT.footprint, 2.0)
    return Received(view, False, at, key, data)


MOVING = scan_of([1.0, 2.0, 2.0, 2.0, 1.0, 1.0, 1.0, 1.0])  # sectors 0, 4-7 static


@pytest.mark.parametrize('moving_first', [False, True])
def test_a_scan_pairs_with_its_moving_scan_either_way_round(moving_first):
    pairs = StaticPairs()
    if moving_first:
        pairs.on_moving((1, 0, 'base_link'), MOVING)
    pairs.on_scan(received((1, 0, 'base_link'), 10.0, [0.5, 2.0, 2.0, 2.0, 0.5, 0.5, 0.5, 0.5]))
    if not moving_first:
        assert pairs.read(10.0).still is None  # not in yet: nothing to fall back on
        pairs.on_moving((1, 0, 'base_link'), MOVING)
    still = pairs.read(10.01).still
    assert still is not None and len(still.centres) == 5 and not pairs.problem(10.01)


def test_a_late_moving_scan_keeps_the_last_pair_briefly():
    pairs = StaticPairs()
    pairs.on_scan(received((1, 0, 'base_link'), 10.0, [0.5] * 8))
    pairs.on_moving((1, 0, 'base_link'), MOVING)
    first = pairs.read(10.0)
    pairs.on_scan(received((1, 100, 'base_link'), 10.1, [0.5] * 8))
    assert pairs.read(10.1 + PAIR_WAIT_SEC / 2) is first  # its moving scan is a little late
    late = pairs.read(10.1 + PAIR_WAIT_SEC + 0.01)
    assert late is not first and late.still is None  # too late: every obstacle moving
    assert 'missing or stale' in pairs.problem(10.1 + PAIR_WAIT_SEC + 0.01)


def test_moving_scans_of_another_header_or_shape_are_not_used():
    pairs = StaticPairs()
    pairs.on_moving((1, 0, 'odom'), MOVING)  # another frame
    pairs.on_moving((2, 0, 'base_link'), MOVING)  # another stamp
    pairs.on_scan(received((1, 0, 'base_link'), 10.0))
    assert pairs.read(11.0).still is None
    pairs.on_moving((1, 0, 'base_link'), scan_of([2.0] * 7, inc=2.0 * math.pi / 7.0))
    assert pairs.read(11.0).still is None and 'does not match' in pairs.problem(11.0)
