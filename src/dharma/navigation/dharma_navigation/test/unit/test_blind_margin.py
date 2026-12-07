"""AUTO turning with a blind rear: swept corners may enter blind sectors by blind.turn_margin_m."""

from __future__ import annotations

import math

import numpy as np
import pytest
from rig import ROBOT, Rig, S, darken, is_zero, sector_scan
from sim import noisy_route, route_of, straight_route

from dharma_navigation.core.config.blind import BlindConfig
from dharma_navigation.core.config.follower import ApproachConfig, FollowerConfig, SafetyConfig
from dharma_navigation.core.config.planner import PlannerConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.approach import FinalApproach
from dharma_navigation.core.follower.guard import MotionGuard
from dharma_navigation.core.follower.state import ScanInput
from dharma_navigation.core.planning.blind import starts_unseen
from dharma_navigation.core.scan import UNSEEN_GAP
from dharma_utils.io import RoutePoint
from dharma_utils.math import Pose2D

REAR = (135.0, 225.0)  # a 270 deg scanner sees everything but the rear quarter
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


@pytest.mark.parametrize('speed', [0.001, 0.01, 0.03, 0.05, 0.09])
@pytest.mark.parametrize('margin', [0.10, 0.0])
def test_slow_reversing_into_a_blind_rear_is_refused_too(speed, margin):
    """Its braking distance is shorter than the gap to the unseen points; it is refused anyway."""
    for wz in (-1.0, -0.1, 0.0, 0.1, 1.0):
        assert guarded(Command(-speed, 0.0, wz), margin).vx == 0.0


def test_slow_forward_driving_with_a_blind_rear_is_still_allowed():
    """Only the side that leads the translation decides: driving forward slowly is untouched."""
    assert guarded(Command(0.03), 0.0) == Command(0.03)


def test_a_turn_with_a_slight_forward_creep_keeps_the_margin_of_a_turn():
    """The longer check of the leading side follows the translation, not a long spiral."""
    creep = Command(0.01, 0.0, 1.0)
    assert guarded(creep, 0.10) == creep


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


def round_the_corner(margin: float, unseen=REAR, controller='holonomic') -> Rig:
    """A holonomic robot with a blind rear on an L route: it turns rather than strafes."""
    route = route_of(noisy_route([(0, 0), (3, 0), (3, 3)], noise=0.0))
    config = FollowerConfig(require_localization=False, blind=BlindConfig(turn_margin_m=margin))
    rig = Rig(route, config, controller=controller)
    rig.sectors, rig.unseen = 72, unseen
    rig.trace = []  # (pose, command, next pose) of every tick that moved
    assert rig.follower.start(rig.pose)[0]
    for _ in range(int(40.0 / rig.dt)):
        before = rig.pose
        decision = rig.tick()
        if decision.command is not None:
            rig.trace.append((before, decision.command, rig.pose))
        if decision.report.state in (S.GOAL_REACHED, S.OFF_PATH, S.BLOCKED):
            break
    return rig


@pytest.mark.parametrize('controller', ['holonomic', 'pure_pursuit'])
def test_with_a_blind_rear_the_l_route_reaches_the_goal_within_the_margin(controller):
    """The goal faces +x after a leg along +y: it drives there first, then turns in place."""
    assert round_the_corner(0.0, controller=controller).state is S.BLOCKED  # strict: refused
    margin = BlindConfig().turn_margin_m
    rig = round_the_corner(margin, controller=controller)
    assert rig.state is S.GOAL_REACHED, rig.decisions[-1].report.message
    assert deepest_cut(rig) <= margin + 0.01  # the guard samples rays and the arc


def test_with_a_blind_sector_an_omni_approach_turns_only_once_in_position():
    approach, goal = FinalApproach(ApproachConfig(), True), Pose2D(3.0, 3.0, 0.0)
    far, there = Pose2D(3.0, 2.8, 1.5), Pose2D(3.0, 2.99, 1.5)
    assert approach.step(far, goal).command.wz != 0.0  # a full scan: both together, as before
    held = approach.step(far, goal, turn_last=True).command
    assert held.wz == 0.0 and held.vx > 0.0
    assert approach.step(there, goal, turn_last=True).command.wz < 0.0


def wedge(unseen) -> np.ndarray:
    """Dense points of a blind sector (robot frame), from the gap beyond the body to 1 m."""
    a = np.radians(np.linspace(unseen[0], unseen[1], 91))
    c, s = np.cos(a), np.sin(a)
    with np.errstate(divide='ignore'):
        edge = np.minimum(
            np.where(c > 0, FP.front, FP.rear) / np.abs(c), FP.half_width / np.abs(s)
        )
    r = (edge + UNSEEN_GAP)[:, None] + np.arange(0.0, 1.0, 0.01)[None, :]
    return np.column_stack(((r * c[:, None]).ravel(), (r * s[:, None]).ravel()))


def depth(points: np.ndarray) -> float:
    """Return how far (m) the body reaches past the nearest edge into points (body frame)."""
    x, y = points[:, 0], points[:, 1]
    inside = np.minimum(np.minimum(FP.front - x, FP.rear + x), FP.half_width - np.abs(y))
    return float(max(0.0, inside.max())) if len(points) else 0.0


def on_arc(c: Command, t: float) -> Pose2D:
    """Return the pose after t (s) at the constant twist c (exact arc)."""
    if abs(c.wz) < 1e-9:
        return Pose2D(c.vx * t, c.vy * t, 0.0)
    a = c.wz * t
    sin, cos = math.sin(a), 1.0 - math.cos(a)
    return Pose2D((c.vx * sin - c.vy * cos) / c.wz, (c.vx * cos + c.vy * sin) / c.wz, a)


def deepest_cut(rig: Rig) -> float:
    """Return how far the body went, or would go braking, into the blind sector at any tick."""
    blind, lim, worst = wedge(rig.unseen), ROBOT.limits, 0.0
    for pose, c, after in rig.trace:
        speed, turn = math.hypot(c.vx, c.vy), abs(c.wz)
        horizon = lim.reaction_time + max(speed / lim.max_decel, turn / lim.max_yaw_accel) / 2.0
        poses = [on_arc(c, t) for t in np.linspace(0.0, horizon, 60)]
        poses.append(pose.inverse() @ after)
        worst = max([worst] + [depth(p.inverse().apply(blind)) for p in poses])
    return worst


SIDES = (100.0, 260.0)


@pytest.mark.parametrize(
    ('unseen', 'margin', 'controller'),
    [
        (REAR, 0.02, 'holonomic'),
        (REAR, 0.02, 'pure_pursuit'),
        (SIDES, 0.03, 'holonomic'),
        (SIDES, 0.03, 'pure_pursuit'),
    ],
)
def test_cutting_the_corner_never_swings_the_body_deeper_than_the_margin_into_it(
    unseen, margin, controller
):
    """Measured on the moves made: the body corners stay within the margin of a blind sector."""
    # REAR at the default 0.10 is not a case: the corners reach only about 5 cm into it anyway
    bound = margin + 0.01  # the guard samples rays and the arc
    free = round_the_corner(1.0, unseen, controller)  # a margin that never binds
    assert deepest_cut(free) > bound  # so this case fails without the margin rule
    rig = round_the_corner(margin, unseen, controller)
    assert rig.trace
    assert deepest_cut(rig) <= bound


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


def test_with_a_blind_rear_an_omni_robot_walks_onto_the_route_before_it_turns():
    """Beside the route and facing it across, it keeps its heading until in position."""
    route = route_of(straight_route(0.0, 4.0))
    config = FollowerConfig(require_localization=False)
    rig = Rig(route, config, pose=Pose2D(1.0, 0.8, -math.pi / 2.0))
    rig.sectors, rig.unseen = 72, REAR
    assert rig.follower.start(rig.pose)[0]
    assert rig.follower.phase is S.JOINING
    tolerance = config.approach.position_tolerance
    turned_on_the_way = []
    for _ in range(int(20.0 / rig.dt)):
        target = route.pose(rig.follower.target)
        off = math.hypot(target.x - rig.pose.x, target.y - rig.pose.y)
        decision = rig.tick()
        joining = decision.report.state is S.JOINING
        if joining and off > tolerance and decision.command.wz != 0.0:
            turned_on_the_way.append((round(off, 3), decision.command.wz))
        if not joining:
            break
    assert rig.state is S.FOLLOWING, rig.decisions[-1].report.message
    assert not turned_on_the_way
