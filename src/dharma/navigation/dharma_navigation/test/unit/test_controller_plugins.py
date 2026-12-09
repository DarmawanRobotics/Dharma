"""Hooks for path controllers from other packages: own avoidance, availability, plan, status."""

from __future__ import annotations

from dataclasses import replace

import numpy as np
import pytest
from rig import ROBOT, Rig, S
from sim import route_of, straight_route

from dharma_navigation.core.avoidance import AvoidanceOut
from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.config.kinematics import for_robot, usable_controllers
from dharma_navigation.core.controllers import CONTROLLERS, ControllerLimits, PathController
from dharma_navigation.core.controllers.base import Command, carrot, to_body
from dharma_utils.config import ConfigError
from dharma_utils.math import Pose2D


class Avoider(PathController):
    """Walk toward a carrot; record every request (stands in for an obstacle-aware planner)."""

    strafes = True
    avoids = True

    def __init__(self, config=None, limits=None):
        super().__init__(config, limits)
        self.requests = []

    def compute(self, request):
        self.requests.append(request)
        target = carrot(request, 0.6)
        self.planned = np.array([target, target + 0.1])
        self.status = {'ok': True, 'solve_ms': 1.5}
        vx, vy = to_body(request.pose, target)
        scale = request.speed / max(np.hypot(vx, vy), 1e-6)
        return Command(vx * scale, vy * scale, 0.0)


class Missing(Avoider):
    """A controller whose library is not installed."""

    @classmethod
    def unavailable(cls):
        return 'no module named solver'


@pytest.fixture
def plugged(monkeypatch):
    """Register Avoider and Missing for this test only."""
    classes = dict(CONTROLLERS._classes, avoider=Avoider, missing=Missing)
    monkeypatch.setattr(CONTROLLERS, '_classes', classes)
    monkeypatch.setattr(CONTROLLERS, '_loaded', True)
    return CONTROLLERS


def straight(length=8.0):
    return route_of([(x, 0.0) for x in np.arange(0.0, length + 0.01, 0.5)], spacing=0.1)


def test_limits_carry_the_robot_body_and_accelerations():
    limits = ControllerLimits.of(ROBOT, 0.05)
    assert (limits.front, limits.rear, limits.half_width) == (0.4, 0.4, 0.28)
    assert (limits.max_vx, limits.max_vy, limits.max_wz) == (0.8, 0.4, 1.0)
    assert (limits.max_accel, limits.max_decel, limits.period_sec) == (0.5, 0.6, 0.05)
    diff = replace(ROBOT, kinematics='diff', limits=replace(ROBOT.limits, max_vy=0.0))
    assert ControllerLimits.of(diff, 0.05).max_vy == 0.0


def test_a_controller_that_cannot_run_here_is_refused_and_not_offered(plugged):
    with pytest.raises(ConfigError, match='missing cannot run on this computer: no module'):
        for_robot(FollowerConfig(controller='missing'), ROBOT)
    assert for_robot(FollowerConfig(controller='avoider'), ROBOT).controller == 'avoider'
    usable = usable_controllers()
    assert 'avoider' in usable and 'missing' not in usable and 'holonomic' in usable


def test_builtins_plan_nothing_and_report_no_status():
    controller = CONTROLLERS.create('holonomic', None, ControllerLimits())
    assert controller.planned is None and controller.status is None and not controller.avoids
    assert CONTROLLERS.get('holonomic').unavailable() is None


def test_an_avoiding_controller_gets_no_path_shift_and_no_avoidance_node(plugged):
    config = for_robot(FollowerConfig(require_localization=False, controller='avoider'), ROBOT)
    assert config.avoidance_mode == 'path_shift'
    rig = Rig(straight(), config, controller='avoider')
    rig.obstacles = np.array([[4.0, 0.9]])  # beside the route: path shift would move away
    rig.avoidance_age = float('inf')  # no obstacle_avoidance_node: it is not needed
    assert rig.follower.start(rig.pose)[0]
    done = rig.run(40.0, until=lambda d: d.report.state in (S.GOAL_REACHED, S.FAILED))
    assert done.report.state is S.GOAL_REACHED, done.report.message
    tracker_requests = rig.follower.controller.requests
    assert tracker_requests and all(r.offset == 0.0 for r in tracker_requests)
    assert all(r.bias.heading_offset == 0.0 for r in tracker_requests)
    assert any(len(r.obstacles) for r in tracker_requests), 'the scan points reach it'


class LaneAvoider(Avoider):
    """Drives a lane 0.8 m left of the route (want), as NeuPAN beside an obstacle on it."""

    want = 0.8

    def __init__(self, config=None, limits=None):
        super().__init__(config, limits)
        self.idled = []

    def idle(self, seconds):
        self.idled.append(seconds)

    def compute(self, request):
        self.lane = self.want
        self.requests.append(request)
        target = request.route.shifted_point(request.s + 0.6, self.lane)
        vx, vy = to_body(request.pose, target)
        scale = request.speed / max(np.hypot(vx, vy), 1e-6)
        return Command(vx * scale, vy * scale, 0.0)


def lanes_rig(monkeypatch, route, want=0.8):
    monkeypatch.setattr(LaneAvoider, 'want', want)
    classes = dict(CONTROLLERS._classes, lanes=LaneAvoider)
    monkeypatch.setattr(CONTROLLERS, '_classes', classes)
    monkeypatch.setattr(CONTROLLERS, '_loaded', True)
    config = for_robot(FollowerConfig(require_localization=False, controller='lanes'), ROBOT)
    return Rig(route, config, controller='lanes')


def test_an_avoiding_controller_on_its_lane_is_not_off_path(monkeypatch):
    """Off path counts from its lane: 0.8 m beside the route it keeps the cruise speed."""
    rig = lanes_rig(monkeypatch, straight(20.0))
    config = rig.config
    assert rig.follower.start(rig.pose)[0]
    rig.run(12.0)
    assert rig.pose.y > 0.7 and rig.follower.state is S.FOLLOWING
    assert rig.follower.tracker.offset == 0.8
    speeds = [r.speed for r in rig.follower.controller.requests[-40:]]
    assert min(speeds) >= config.speed.cruise - 1e-6, 'not slowed to min_speed off path'


def test_the_lane_counts_once_the_robot_comes_near_it(monkeypatch):
    """Review of #82: its lane jumps; counted at once, the swerve onto it was off path."""
    rig = lanes_rig(monkeypatch, straight(20.0))
    assert rig.follower.start(rig.pose)[0]
    lead = rig.config.path_shift.max_lead
    for _ in range(60):  # 3 s onto the lane, at most max_lead from the robot
        rig.tick()
        tracker = rig.follower.tracker
        assert abs(tracker.offset - tracker.lateral(rig.pose)) <= lead + 0.05
    speeds = [r.speed for r in rig.follower.controller.requests[36:60]]
    assert rig.pose.y < 0.65 and min(speeds) == pytest.approx(rig.config.speed.cruise)
    monkeypatch.setattr(LaneAvoider, 'want', -1.0)  # across: 1.6 m from the robot at once
    rig.run(8.0)
    assert rig.follower.state is S.FOLLOWING and rig.pose.y < -0.7


def test_a_lane_beside_a_corner_does_not_skip_it(monkeypatch):
    """Review of #82: on the route before a left corner, lane 1.0: the progress jumped past it."""
    route = route_of(straight_route(0.0, 5.0) + [(5.0, 0.1 * i) for i in range(1, 51)])
    for x, lane in ((3.5, 1.0), (4.0, 0.6)):  # it went to 5.0, the robot 1.5 / 1.0 m beside
        tracker = lanes_rig(monkeypatch, route).follower.tracker
        tracker.controller.lane = lane
        tracker.progress.reset(x)
        for _ in range(10):
            s = tracker.advance(Pose2D(x, 0.0, 0.0), 0.05)
        assert s == pytest.approx(x) and tracker.offset == pytest.approx(0.25)


def test_a_controller_hears_how_long_it_was_not_driven(monkeypatch):
    """A pause or a hold: a plan timed by the controller's own clock goes on (neupan)."""
    rig = lanes_rig(monkeypatch, straight(20.0))
    assert rig.follower.start(rig.pose)[0]
    rig.run(1.0)
    controller = rig.follower.controller
    assert controller.idled == []
    rig.follower.pause()
    rig.run(2.0)
    rig.follower.configure(rig.config)  # new parameters meanwhile: the pause still counts
    rig.follower.resume()
    rig.run(0.5)
    assert controller.idled == [pytest.approx(2.0)]


def test_an_emergency_still_holds_an_avoiding_controller(plugged):
    config = FollowerConfig(require_localization=False, controller='avoider')
    rig = Rig(straight(), for_robot(config, ROBOT), controller='avoider')
    rig.avoidance = AvoidanceOut(emergency=True)
    assert rig.follower.start(rig.pose)[0]
    rig.run(2.0)
    assert abs(rig.pose.x) < 0.05, 'an emergency of navigation/avoidance holds every controller'


def test_the_points_without_data_are_passed_apart(plugged):
    config = FollowerConfig(require_localization=False, controller='avoider')
    rig = Rig(straight(), for_robot(config, ROBOT), controller='avoider')
    rig.sectors, rig.unseen = 72, (170.0, 190.0)  # behind the robot: no data
    assert rig.follower.start(rig.pose)[0]
    rig.run(1.0)
    request = rig.follower.controller.requests[-1]
    assert len(request.unseen) and len(request.obstacles) >= len(request.unseen)
    tail = request.obstacles[len(request.obstacles) - len(request.unseen) :]
    assert np.allclose(tail, request.unseen)
    assert np.all(request.unseen[:, 0] < 0.0), 'the unseen points lie behind'


def test_reset_forgets_the_plan(plugged):
    controller = CONTROLLERS.create('avoider', None, ControllerLimits())
    controller.planned = np.zeros((3, 2))
    controller.reset()
    assert controller.planned is None
