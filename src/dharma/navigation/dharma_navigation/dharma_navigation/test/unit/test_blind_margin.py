"""AUTO turning with a blind rear: swept corners may enter blind sectors by blind.turn_margin_m."""

from __future__ import annotations

import math

import numpy as np
import pytest
from rig import ROBOT, Rig, S, darken, is_zero, sector_scan
from sim import noisy_route, route_of, straight_route

from dharma_navigation.core.config.blind import BlindConfig
from dharma_navigation.core.config.follower import FollowerConfig, SafetyConfig
from dharma_navigation.core.config.planner import PlannerConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.guard import MotionGuard
from dharma_navigation.core.follower.state import ScanInput
from dharma_navigation.core.planning.blind import starts_unseen
from dharma_utils.io import RoutePoint
from dharma_utils.math import Pose2D

REAR = (135.0, 225.0)  # a 270 deg scanner sees everything but the rear quarter
REAR_FACE = (145.0, 215.0)  # only the directions behind the rear face are blind
TURN = Command(0.0, 0.0, 1.0)  # its braking arc swings the rear corners about 5 cm into REAR
FP = ROBOT.footprint


def guard(margin: float) -> MotionGuard:
    return MotionGuard(ROBOT, SafetyConfig(), margin)


def scan_input(unseen) -> ScanInput:
    data = darken(sector_scan(np.zeros((0, 2)), 72), *unseen)
    view = data.view(FP, guard(0.0).reach())
    return ScanInput.of(view, not view.seen, 0.0)


def guarded(command: Command, margin: float, unseen=REAR) -> Command:
    return guard(margin).scan_limit(command, scan_input(unseen)).command


def test_the_turn_margin_defaults_to_ten_centimetres_on_both_nodes():
    assert BlindConfig().turn_margin_m == pytest.approx(0.10)
    assert FollowerConfig().blind.turn_margin_m == pytest.approx(0.10)
    assert PlannerConfig().blind.turn_margin_m == pytest.approx(0.10)


def test_the_follower_guard_takes_the_turn_margin_from_its_configuration():
    config = FollowerConfig(require_localization=False, blind=BlindConfig(turn_margin_m=0.07))
    rig = Rig(route_of(straight_route(0.0, 2.0)), config)
    assert rig.follower.guard.turn_margin == pytest.approx(0.07)


def test_a_turn_whose_corners_stay_within_the_margin_is_allowed():
    assert guarded(TURN, 0.10) == TURN


def test_a_turn_whose_corners_go_beyond_the_margin_is_refused():
    assert guarded(TURN, 0.02).wz == 0.0
    assert guarded(TURN, 0.0).wz == 0.0


def test_a_blind_rear_still_allows_driving_straight_forward():
    assert guarded(Command(0.5), 0.10) == Command(0.5)


def test_the_margin_never_lets_the_robot_reverse_into_a_blind_rear():
    """Its braking distance at 0.2 m/s (8 cm) is within the margin; reversing is still refused."""
    assert guarded(Command(-0.2), 0.10).vx == 0.0
    assert guarded(Command(-0.3), 0.10).vx == 0.0


@pytest.mark.parametrize('speed', [0.03, 0.05, 0.09])
@pytest.mark.parametrize('margin', [0.10, 0.0])
def test_slow_reversing_into_a_blind_rear_is_refused_too(speed, margin):
    """Its braking distance is shorter than the gap to the unseen points; it is refused anyway."""
    assert guarded(Command(-speed), margin).vx == 0.0
    assert guarded(Command(-speed, 0.0, 0.1), margin).vx == 0.0


def test_slow_forward_driving_with_a_blind_rear_is_still_allowed():
    """Only the side that leads the translation decides: driving forward slowly is untouched."""
    assert guarded(Command(0.03), 0.0) == Command(0.03)


def test_a_turn_refused_for_a_blind_sector_counts_as_stalled():
    """The follower then goes BLOCKED and replans instead of holding without a word."""
    result = guard(0.0).scan_limit(TURN, scan_input(REAR))
    assert is_zero(result.command) and result.stalled


def test_an_arc_whose_turn_takes_the_body_deep_into_a_blind_sector_is_refused():
    """Reversing while turning swings the rear well past the margin (about 45 cm)."""
    assert is_zero(guarded(Command(-0.6, 0.0, -0.6), 0.10))


def test_a_forward_arc_with_a_blind_rear_keeps_its_turn_within_the_margin():
    arc = Command(0.5, 0.0, 0.8)
    assert guarded(arc, 0.10) == arc


def round_the_corner(margin: float, unseen=REAR_FACE) -> Rig:
    """A holonomic robot with a blind rear on an L route, turning to the yaw of every leg."""
    route = route_of(noisy_route([(0, 0), (3, 0), (3, 3)], noise=0.0))
    config = FollowerConfig(require_localization=False, blind=BlindConfig(turn_margin_m=margin))
    rig = Rig(route, config, controller='holonomic')
    rig.sectors, rig.unseen = 72, unseen
    assert rig.follower.start(rig.pose)[0]
    for _ in range(int(40.0 / rig.dt)):
        if rig.tick().report.state in (S.GOAL_REACHED, S.OFF_PATH, S.BLOCKED):
            break
    return rig


def test_the_margin_lets_a_holonomic_robot_with_a_blind_rear_turn_round_a_corner():
    assert round_the_corner(0.0).state is S.BLOCKED  # strict: its turns are refused
    assert round_the_corner(0.10).state is S.GOAL_REACHED


def test_a_holonomic_robot_does_not_strafe_into_a_blind_quarter_beside_its_rear():
    """REAR reaches along the sides (the rear corners are at 145 deg): strafing would enter it."""
    rig = round_the_corner(0.10, REAR)
    assert rig.state is S.BLOCKED and rig.pose.y < 1.0


START = Pose2D(2.0, 1.0, math.pi / 2)
UNSEEN = darken(sector_scan(np.zeros((0, 2)), 72), *REAR).view(FP, 1.5).unseen


def path(*xy_yaw) -> list[RoutePoint]:
    return [RoutePoint(x, y, yaw) for x, y, yaw in xy_yaw]


def test_a_path_that_turns_on_the_spot_within_the_margin_is_not_refused():
    """A quarter turn on the spot swings the rear corners less than 10 cm into the rear."""
    turn = path((2.0, 1.0, 0.0), (2.1, 1.0, 0.0), (2.2, 1.0, 0.0))
    assert not starts_unseen(FP, START, turn, UNSEEN, 1.0, 0.10)
    assert starts_unseen(FP, START, turn, UNSEEN, 1.0, 0.0)


def test_a_path_backward_is_refused_whatever_the_margin():
    back = path((2.0, 0.95, math.pi / 2), (2.0, 0.9, math.pi / 2))
    assert starts_unseen(FP, START, back, UNSEEN, 1.0, 0.10)


def test_the_follower_reports_a_turn_margin_wider_than_the_one_of_the_mux():
    """A wider margin plans turns the mux refuses; an unknown mux margin is not checked."""
    config = FollowerConfig(blind=BlindConfig(turn_margin_m=0.10))
    lateral = config.safety.lateral_margin
    assert any('turn_margin' in p for p in config.check_control(lateral, 0.0, 0.0, 0.05))
    assert not config.check_control(lateral, 0.0, 0.0, 0.10)
    assert not config.check_control(lateral, 0.0, 0.0, None)


def test_the_control_check_asks_the_mux_for_its_turn_margin():
    from rcl_interfaces.msg import ParameterType, ParameterValue

    from dharma_navigation.utils.control_check import FIELD_PARAMETERS, ControlFieldCheck

    class Future:
        def result(self):
            values = [ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=v)
                      for v in (0.1, 0.5, 0.15, 0.05)]  # fmt: skip
            return type('Response', (), {'values': values})()

    seen = []
    check = ControlFieldCheck(None, '', lambda *values: seen.append(values) or [])
    check.timer = type('Timer', (), {'cancel': lambda self: None})()
    check.node = type('Node', (), {'log': type('Log', (), {'info': lambda *a, **k: None})()})()
    check.on_answer(Future())
    assert 'blind.turn_margin_m' in FIELD_PARAMETERS
    assert seen == [(0.1, 0.5, 0.15, 0.05)]
