"""Turns in place fast enough to stay in place (turn.pivot_min_rate) with a stopping profile."""

from __future__ import annotations

from collections import deque
from dataclasses import replace
import math

import pytest
from rig import Rig, S
from sim import noisy_route, route_of, step, straight_route
from test_blind_margin import REAR
from test_detour import ROUTE as DETOUR_ROUTE
from test_detour import pocket

from dharma_navigation.core.avoidance import AvoidanceOut
from dharma_navigation.core.config.follower import ApproachConfig, FollowerConfig, TurnConfig
from dharma_navigation.core.controllers import CONTROLLERS, ControllerLimits
from dharma_navigation.core.controllers.base import Command, TrackRequest
from dharma_navigation.core.follower.pivot import TOLERANCE, is_pivot, pivot_rate, stopping_rate
from dharma_navigation.core.path.route import Route
from dharma_utils.io import RoutePoint
from dharma_utils.math import Pose2D, angle_diff
from dharma_utils.robot import Footprint, Limits, RobotProfile

LIMITS = Limits(
    max_vx=0.8, max_vy=0.4, max_wz=1.0, max_accel=0.5, max_decel=0.6, max_yaw_accel=1.6
)  # the S10's yaw braking
ROBOT = RobotProfile(footprint=Footprint(front=0.4, rear=0.4, half_width=0.28), limits=LIMITS)
FLOOR = 0.6  # rad/s, turn.pivot_min_rate
BOOST = TurnConfig(pivot_min_rate=FLOOR)
COAST = BOOST.coast
UNTIL = COAST + FLOOR**2 / (2.0 * LIMITS.max_yaw_accel)  # rad: the profile takes over here
LEFT = math.pi / 2.0


def test_off_by_default_nothing_is_raised():
    assert TurnConfig().pivot_min_rate == 0.0
    assert FollowerConfig().turn == TurnConfig()
    for command in (Command(0.0, 0.0, 0.1), Command(0.0, 0.0, -0.05), Command(0.3, 0.0, 0.1)):
        assert pivot_rate(command, 1.0, TurnConfig(), LIMITS) is command
        assert pivot_rate(command, -1.0, TurnConfig(coast=0.0), LIMITS) is command


def test_a_slow_turn_in_place_is_raised_to_pivot_min_rate_its_sign_kept():
    assert pivot_rate(Command(0.0, 0.0, 0.2), 1.0, BOOST, LIMITS) == Command(0.0, 0.0, FLOOR)
    assert pivot_rate(Command(0.0, 0.0, -0.2), -1.0, BOOST, LIMITS) == Command(0.0, 0.0, -FLOOR)
    fast = TurnConfig(pivot_min_rate=3.0)  # never above the robot's max_wz
    assert pivot_rate(Command(0.0, 0.0, 0.2), 3.0, fast, LIMITS).wz == pytest.approx(1.0)
    creeping = Command(0.01, -0.015, 0.2)  # a translation this small is still a turn in place
    assert is_pivot(creeping)
    assert pivot_rate(creeping, 1.0, BOOST, LIMITS) == Command(0.01, -0.015, FLOOR)


def test_a_turn_while_driving_is_not_raised():
    for command in (Command(0.1, 0.0, 0.2), Command(0.0, 0.05, 0.2), Command(-0.03, 0.0, 0.2)):
        assert not is_pivot(command)
        assert pivot_rate(command, 1.0, BOOST, LIMITS) is command


def test_the_stopping_profile_caps_the_raise_near_the_heading():
    near = COAST + 0.03  # the profile allows sqrt(2 a 0.03) = 0.31 rad/s here
    allowed = math.sqrt(2.0 * LIMITS.max_yaw_accel * 0.03)
    assert stopping_rate(near, COAST, LIMITS.max_yaw_accel) == pytest.approx(allowed)
    assert pivot_rate(Command(0.0, 0.0, 0.1), near, BOOST, LIMITS).wz == pytest.approx(allowed)
    assert pivot_rate(Command(0.0, 0.0, -0.1), -near, BOOST, LIMITS).wz == pytest.approx(-allowed)
    assert stopping_rate(UNTIL, COAST, LIMITS.max_yaw_accel) == pytest.approx(FLOOR)
    # within the coast it has braked to 0: the phase's own law goes on (it stops in tolerance)
    inside = Command(0.0, 0.0, 0.1)
    assert pivot_rate(inside, COAST, BOOST, LIMITS) is inside
    # with no coast allowed a turn within TOLERANCE of its heading is still not raised
    bare = TurnConfig(pivot_min_rate=FLOOR, coast=0.0)
    assert pivot_rate(inside, 0.9 * TOLERANCE, bare, LIMITS) is inside
    assert pivot_rate(inside, 2.0 * TOLERANCE, bare, LIMITS).wz > 0.1


def test_a_faster_turn_is_never_slowed():
    fast = Command(0.0, 0.0, 0.9)
    assert pivot_rate(fast, 1.0, BOOST, LIMITS) is fast
    tail = Command(0.0, 0.0, 0.3)  # the phase's law above the profile (the last degrees)
    assert pivot_rate(tail, COAST + 0.01, BOOST, LIMITS) is tail


def test_a_turn_away_from_the_error_without_one_or_a_zero_is_not_raised():
    left = Command(0.0, 0.0, 0.2)
    for error in (None, -1.0, math.nan, 0.0):
        assert pivot_rate(left, error, BOOST, LIMITS) is left
    zero = Command()
    assert pivot_rate(zero, 1.0, BOOST, LIMITS) is zero


def test_the_holonomic_controller_reports_the_heading_error_it_turns_toward():
    limits = ControllerLimits(0.8, 0.4, 1.0)
    controller = CONTROLLERS.create('holonomic', None, limits)
    route = route_of(straight_route(0.0, 10.0))
    pose = Pose2D(0.0, 0.0, -0.4)
    request = TrackRequest(route, 0.0, pose, 0.0, 0.05)  # held: speed 0
    command = controller.update(request)
    assert command.vx == command.vy == 0.0
    assert controller.heading_error == pytest.approx(0.4)
    assert command.wz == pytest.approx(1.5 * 0.4)
    controller.reset()
    assert controller.heading_error is None
    assert CONTROLLERS.create('pure_pursuit', None, limits).heading_error is None


class LagRig(Rig):
    """The rig with a robot whose yaw rate follows the command late and brakes at most accel."""

    def __init__(self, *args, delay=2, accel=2.1, **kwargs):
        super().__init__(*args, **kwargs)
        self.late = deque([0.0] * delay)  # ticks from the command to the legs
        self.rate, self.accel = 0.0, accel  # rad/s; rad/s^2 (the S10 brakes at about 2.1)

    def tick(self, move: bool = True):
        decision = self.follower.tick(self.inputs())
        self.decisions.append(decision)
        if decision.command is not None:
            self.commands.append(decision.command)
        self.late.append(decision.command.wz if decision.command is not None else 0.0)
        self.coast(self.late.popleft())
        return decision

    def coast(self, want: float = 0.0):
        step_max = self.accel * self.dt
        self.rate += max(-step_max, min(step_max, want - self.rate))
        self.pose = step(self.pose, 0.0, 0.0, self.rate, self.dt)
        self.t += self.dt


def goal_turn(turn=BOOST, yaw=LEFT, tolerance=3.0, rig_type=LagRig, obstacles=None, **kwargs):
    """Turn in place at the goal from heading 0 to yaw; return the rig and (error, wz) per tick."""
    points = [RoutePoint(0.1 * i, 0.0, 0.0) for i in range(10)] + [RoutePoint(1.0, 0.0, yaw)]
    approach = ApproachConfig(yaw_tolerance_deg=tolerance)
    cfg = FollowerConfig(require_localization=False, approach=approach, turn=turn)
    rig = rig_type(
        Route.from_points(points), cfg, robot=ROBOT, pose=Pose2D(1.0, 0.0, 0.0), **kwargs
    )
    if obstacles is not None:
        rig.obstacles = obstacles
    assert rig.follower.start(rig.pose)[0]
    trace = []
    for _ in range(400):
        error = angle_diff(yaw, rig.pose.yaw)
        decision = rig.tick()
        trace.append((error, decision.command.wz))
        if decision.report.state is not S.APPROACHING:
            break
    return rig, trace


def settled(rig: LagRig, yaw: float) -> list[float]:
    """Let the robot coast to a stop; return its heading errors (rad, + short of yaw) meanwhile."""
    errors = []
    for _ in range(40):
        rig.late.append(0.0)
        rig.coast(rig.late.popleft())
        errors.append(math.copysign(1.0, yaw) * angle_diff(yaw, rig.pose.yaw))
    return errors


@pytest.mark.parametrize('yaw', [LEFT, -LEFT])
@pytest.mark.parametrize('delay', [0, 2, 4])
@pytest.mark.parametrize('rate', [FLOOR, 1.0])
def test_a_raised_90_deg_turn_ends_on_the_heading_without_overshoot(yaw, delay, rate):
    """A late robot that brakes at 2.1 rad/s^2: within tolerance, no further past than coast."""
    rig, trace = goal_turn(TurnConfig(pivot_min_rate=rate), yaw=yaw, delay=delay)
    assert rig.state is S.GOAL_REACHED, rig.decisions[-1].report.message
    sign = math.copysign(1.0, yaw)
    errors = [sign * error for error, _ in trace] + settled(rig, yaw)
    assert min(errors) >= -COAST  # never past the heading by more than the coast allowance
    if delay <= 2:  # as the S10 (0.4 s to stop from 0.8 rad/s): it stopped within the tolerance
        assert abs(errors[-1]) <= math.radians(3.0) + 1e-9
    assert all(sign * wz >= 0.0 for _, wz in trace)  # one way: no hunting round the heading


@pytest.mark.parametrize('yaw', [LEFT, -LEFT])
def test_the_raised_turn_stays_at_pivot_min_rate_until_the_profile_takes_over(yaw):
    rig, trace = goal_turn(yaw=yaw, rig_type=Rig)  # it turns as commanded: the profile exactly
    rates = [abs(wz) for _, wz in trace]
    up = next(i for i, rate in enumerate(rates) if rate >= FLOOR - 1e-9)
    # the shaper ramps it up at max_yaw_accel: no longer than that at a low rate
    assert up * rig.dt <= FLOOR / LIMITS.max_yaw_accel + rig.dt + 1e-9
    held = [rate for (error, _), rate in zip(trace[up:], rates[up:]) if abs(error) > UNTIL]
    assert held and min(held) >= FLOOR - 1e-9
    # then it brakes along the profile, never faster than it allows plus one slew step
    slew = LIMITS.max_yaw_accel * rig.dt
    for error, rate in zip((e for e, _ in trace[up:]), rates[up:]):
        if abs(error) <= UNTIL:
            phase_law = min(max(1.5 * abs(error), 0.1), 0.6)  # the approach's own law
            allowed = max(stopping_rate(error, COAST, LIMITS.max_yaw_accel), phase_law)
            assert rate <= allowed + slew + 1e-9


def test_off_the_turn_is_as_today_and_the_raised_one_is_quicker():
    _, today = goal_turn(TurnConfig())
    _, coast_only = goal_turn(TurnConfig(coast=0.3))  # off: the other turn.* change nothing
    assert coast_only == today
    _, raised = goal_turn()
    assert len(raised) < len(today)
    slow = [abs(wz) for error, wz in today if abs(error) > UNTIL and 0.0 < abs(wz) < FLOOR]
    assert slow  # today's law slows down from 23 deg on (1.5 rad/s per rad, at most 0.6)


def test_a_small_heading_correction_while_driving_is_unchanged():
    """Following a straight route from 10 and 30 deg off its heading: the same commands."""
    for off in (10.0, 30.0, -30.0):
        runs = []
        for turn in (TurnConfig(), BOOST):
            cfg = FollowerConfig(require_localization=False, turn=turn)
            route = route_of(straight_route(0.0, 6.0))
            rig = Rig(route, cfg, robot=ROBOT, pose=Pose2D(0.3, 0.05, math.radians(off)))
            assert rig.follower.start(rig.pose)[0]
            rig.run(4.0)
            runs.append(rig.commands)
        assert runs[0] == runs[1]
        assert max(abs(c.wz) for c in runs[1]) > 0.05  # it did turn, while driving


def test_an_omni_approach_that_moves_and_turns_together_is_unchanged():
    """Not yet in position, x, y and yaw together: a turn while driving, as today."""
    runs = []
    for turn in (TurnConfig(), BOOST):
        points = [RoutePoint(0.1 * i, 0.0, 0.0) for i in range(10)] + [RoutePoint(1.0, 0.0, 0.5)]
        cfg = FollowerConfig(require_localization=False, turn=turn)
        rig = Rig(Route.from_points(points), cfg, robot=ROBOT, pose=Pose2D(0.7, 0.1, 0.0))
        assert rig.follower.start(rig.pose)[0]
        rig.run(1.0)
        runs.append(rig.commands)
    moving = [c for c in runs[1] if c.speed > 0.02 and abs(c.wz) > 0.0]
    assert moving and runs[0][: len(moving)] == runs[1][: len(moving)]


def test_the_controllers_own_turn_in_place_while_held_is_raised():
    """An emergency holds the forward motion (path shift slides): the heading turn is raised."""
    rates = []
    for turn in (TurnConfig(), BOOST):
        cfg = FollowerConfig(require_localization=False, turn=turn)
        route = route_of(straight_route(0.0, 10.0))
        rig = Rig(route, cfg, robot=ROBOT, pose=Pose2D(0.5, 0.0, math.radians(-20.0)))
        assert rig.follower.start(rig.pose)[0]
        rig.avoidance = AvoidanceOut(emergency=True)
        rig.run(1.0)
        assert all(c.speed < 1e-9 for c in rig.commands)  # held: it only turns
        rates.append(max(c.wz for c in rig.commands))
    assert rates[0] < 0.5
    assert rates[1] == pytest.approx(FLOOR)


def test_a_corner_turn_in_place_is_raised():
    """A blind rear: the omni robot turns in place at the corner of an L, faster with the boost."""
    seconds = []
    for turn in (TurnConfig(), BOOST):
        route = route_of(noisy_route([(0, 0), (3, 0), (3, 3)], noise=0.0))
        rig = Rig(route, FollowerConfig(require_localization=False, turn=turn), robot=ROBOT)
        rig.sectors, rig.unseen = 72, REAR
        assert rig.follower.start(rig.pose)[0]
        corner = []
        for _ in range(int(40.0 / rig.dt)):
            decision = rig.tick()
            c = decision.command
            if rig.follower.tracker.corner.after is not None and c.speed < 1e-9 and c.wz:
                corner.append((angle_diff(rig.follower.tracker.corner.after, rig.pose.yaw), c))
            if decision.report.state in (S.GOAL_REACHED, S.BLOCKED, S.OFF_PATH):
                break
        assert rig.state is S.GOAL_REACHED, rig.decisions[-1].report.message
        if turn.pivot_min_rate:
            up = next(i for i, (_, c) in enumerate(corner) if c.wz >= FLOOR - 1e-9)
            held = [c.wz for error, c in corner[up:] if abs(error) > UNTIL + 0.05]
            assert held and min(held) >= FLOOR - 1e-9  # smoothed: a tick's lag at the end
        seconds.append(len(corner) * rig.dt)
    assert seconds[1] < seconds[0]


def test_a_detour_turn_toward_a_gap_is_raised():
    """In a pocket the robot turns in place toward the gap: at pivot_min_rate for longer."""
    turning = []
    for turn in (TurnConfig(), BOOST):
        cfg = FollowerConfig(require_localization=False, turn=turn)
        rig = Rig(DETOUR_ROUTE, cfg, robot=ROBOT, pose=Pose2D(4.0, 0.0, 0.0))
        rig.obstacles = pocket()
        assert rig.follower.start(rig.pose)[0]
        rig.run(30.0)
        assert rig.pose.x > 9.0 and abs(rig.pose.y) < 0.1  # through the gap and back
        pairs = zip(rig.decisions, rig.commands)
        turning.append([c.wz for d, c in pairs if d.report.message.startswith('detour: turning')])
    assert len(turning[1]) < len(turning[0])
    at_floor = [sum(1 for wz in rates if abs(wz) >= FLOOR - 1e-3) for rates in turning]
    assert at_floor[1] > at_floor[0]


def test_the_phase_turn_goes_before_the_controllers_and_the_boost_is_live():
    target = Command(0.0, 0.0, 0.2)
    rig = Rig(route_of(straight_route(0.0, 6.0)), FollowerConfig(require_localization=False))
    rig.follower.turn_wanted = 0.5  # a phase turning in place (a detour) asks for 0.5 rad
    assert rig.follower._pivot(target) is target  # off
    rig.follower.configure(replace(rig.follower.config, turn=BOOST))  # live
    assert rig.follower._pivot(target).wz == pytest.approx(FLOOR)
    rig.follower.turn_wanted, rig.follower.heading_error = None, 0.5  # the controller's own
    assert rig.follower._pivot(target).wz == pytest.approx(FLOOR)
    rig.follower.turn_wanted = 0.05  # the phase's own turn wins: nearly there
    assert rig.follower._pivot(target) is target
