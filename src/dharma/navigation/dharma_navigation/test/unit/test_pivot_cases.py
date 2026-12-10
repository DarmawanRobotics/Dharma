"""A raised turn in place (turn.pivot_min_rate) is still slowed or stopped as any turn."""

# The motion guard, the known-free rule and the mux's field check the faster turn: they may
# slow or stop it, and the follower handles the cut turn as before (no fight, no hunting).

from __future__ import annotations

from dataclasses import replace
import math

from creep_rig import CreepRig, making, rig_at_the_end
from creep_rig import config as creep_config
import numpy as np
import pytest
from rig import Rig, S
from test_pivot import BOOST, FLOOR, LEFT, LIMITS, ROBOT, LagRig, goal_turn

from dharma_navigation.core.config.follower import ApproachConfig, FollowerConfig, TurnConfig
from dharma_navigation.core.follower.state import ScanInput
from dharma_navigation.core.path.route import Route
from dharma_utils.io import RoutePoint
from dharma_utils.math import Pose2D
from dharma_utils.robot import RobotProfile
from dharma_utils.safety import KnownFreeConfig, UnseenSpace


class UnseenRig(LagRig):
    """The lagging rig whose scan carries unseen space beside the body (known-free rule)."""

    def __init__(self, *args, unknown=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.unknown = unknown

    def scan(self) -> ScanInput:
        out = super().scan()
        return ScanInput(out.points, out.blocked, out.age, out.centres, out.unseen, self.unknown)


def test_the_known_free_rule_still_caps_a_raised_turn_and_it_is_not_fought():
    n = 360
    inc = 2.0 * math.pi / n
    theta = -math.pi + (np.arange(n) + 0.5) * inc
    slab = np.where(np.abs(np.cos(theta)) * 0.5 < 0.267, 0.05, 5.0)  # beside the body
    drift = RobotProfile(footprint=ROBOT.footprint, limits=replace(LIMITS, turn_drift=0.12))
    space = UnseenSpace.of(drift.footprint, -math.pi, inc, slab, 5.0)
    kf = KnownFreeConfig(enabled=True, turn_drift_rate=0.3)
    points = [RoutePoint(0.1 * i, 0.0, 0.0) for i in range(10)] + [RoutePoint(1.0, 0.0, LEFT)]
    slow = ApproachConfig(max_yaw_rate=0.2)  # the phase asks for less than the cap
    peaks = []
    for turn in (TurnConfig(), BOOST):
        cfg = FollowerConfig(require_localization=False, known_free=kf, approach=slow, turn=turn)
        route = Route.from_points(points)
        rig = UnseenRig(route, cfg, robot=drift, pose=Pose2D(1.0, 0.0, 0.0), unknown=space)
        assert rig.follower.start(rig.pose)[0]
        rig.run(20.0, until=lambda d: d.report.state is not S.APPROACHING)
        assert rig.state is S.GOAL_REACHED, rig.decisions[-1].report.message
        peaks.append(max(c.wz for c in rig.commands))
    assert peaks[0] == pytest.approx(0.2)
    rates = [c.wz for c in rig.commands]
    assert max(rates) == pytest.approx(0.3)  # raised to the cap, not to pivot_min_rate
    assert min(rates) >= 0.0  # one way
    top = rates.index(max(rates))
    assert all(b <= a + 1e-9 for a, b in zip(rates[top:], rates[top + 1 :]))  # no fight


def test_a_turn_the_guard_refuses_is_refused_raised_too():
    """Something just beside the front-left corner: no left turn, raised or not; as today."""
    yaw = math.radians(20.0)  # today 0.52 rad/s (1.5 per rad), raised to 0.6
    free = [goal_turn(turn, yaw=yaw, rig_type=Rig)[1] for turn in (TurnConfig(), BOOST)]
    assert max(wz for _, wz in free[0]) < 0.55
    assert max(wz for _, wz in free[1]) == pytest.approx(FLOOR)
    beside = np.array([[1.373, 0.286]])  # 6 mm off the left side, within the corner's sweep
    turns = (TurnConfig(), BOOST)
    runs = [goal_turn(turn, yaw=yaw, rig_type=Rig, obstacles=beside) for turn in turns]
    assert runs[0][1] == runs[1][1]  # the same (zero) commands
    rig = runs[1][0]
    assert rig.state is S.BLOCKED, rig.decisions[-1].report.message
    assert all(wz == 0.0 for _, wz in runs[1][1])
    assert abs(rig.pose.yaw) < 1e-9


@pytest.mark.parametrize('yaw', [math.pi / 2.0, -math.pi / 2.0])
def test_a_creeping_robot_near_a_wall_still_makes_room_and_turns_without_touching(yaw):
    """The guard and the mux cut the raised turn of a body that walks on as they cut it today."""
    cfg = creep_config()
    slow = replace(cfg.approach, max_yaw_rate=0.3)  # the phase alone: 0.3 rad/s at most
    rig = rig_at_the_end(replace(cfg, approach=slow, turn=BOOST), yaw=yaw)
    rig.run(10.0, until=making)
    assert making(rig.decisions[-1]), rig.decisions[-1].report.message
    rig.run(30.0, until=lambda d: d.report.state is S.GOAL_REACHED)
    assert rig.state is S.GOAL_REACHED, rig.decisions[-1].report.message
    assert min(rig.gaps) > 0.0  # never touched the wall, creeping included
    assert max(abs(c.wz) for c in rig.commands) == pytest.approx(FLOOR)


def test_a_creeping_robot_walks_less_far_when_raised():
    """The legs walk on at the same speed whatever the rate: a quicker turn walks less far."""
    walked = []
    for rate in (0.0, FLOOR, 1.0):
        rig = creep_turn(TurnConfig(pivot_min_rate=rate))
        assert rig.state is S.GOAL_REACHED, rig.decisions[-1].report.message
        walked.append(math.hypot(rig.pose.x - 1.0, rig.pose.y))
    assert walked[0] > walked[1] > walked[2]
    assert walked[2] < 0.75 * walked[0]  # as fast as the vendor remote turns: a quarter less


def creep_turn(turn: TurnConfig) -> CreepRig:
    """A 90 deg turn at the goal of a robot that walks 0.08 m/s forward while it turns."""
    creep = replace(LIMITS, turn_forward_left=0.08, turn_forward_right=0.08, turn_settle_time=0.0)
    points = [RoutePoint(0.1 * i, 0.0, 0.0) for i in range(10)] + [RoutePoint(1.0, 0.0, LEFT)]
    approach = ApproachConfig(position_tolerance=0.3, yaw_tolerance_deg=3.0)
    cfg = FollowerConfig(require_localization=False, approach=approach, turn=turn)
    robot = RobotProfile(footprint=ROBOT.footprint, limits=creep)
    rig = CreepRig(Route.from_points(points), cfg, robot=robot, pose=Pose2D(1.0, 0.0, 0.0))
    assert rig.follower.start(rig.pose)[0]
    rig.run(20.0, until=lambda d: d.report.state is not S.APPROACHING)
    return rig
