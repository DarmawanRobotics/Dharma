"""The controller around a stand-in for NeuPAN: runs without NeuPAN, torch or cvxpy."""

from __future__ import annotations

from dataclasses import replace
import math
import os
import sys

import numpy as np
import pytest
from s10_sim import S10, straight_route

from dharma_navigation.core.controllers import CONTROLLERS, TrackRequest
from dharma_neupan import controller as module
from dharma_neupan.config import NeuPANConfig
from dharma_neupan.controller import NeuPANController, initial_path, no_retreat, route_samples
from dharma_neupan.planner import build_planner, check_body, checkpoint_path, load_neupan
from dharma_utils.config import ConfigError, build
from dharma_utils.math import Pose2D
from dharma_utils.plugins import entry_points


class Planner:
    """Stands in for NeuPAN: a fixed map-frame velocity and the states it plans with it."""

    def __init__(self):
        self.velocity, self.stop, self.fail = (0.3, 0.1), False, False
        self.points, self.paths, self.resets = [], [], 0
        self.cur_vel_array = np.ones((2, 10))

    def reset(self):
        self.resets += 1

    def set_initial_path(self, path):
        self.paths.append(path)

    def set_reference_speed(self, speed):
        self.speed = speed

    def forward(self, state, points):
        if self.fail:
            raise RuntimeError('the solver failed')
        self.points.append(points)
        vx, vy = self.velocity  # 0.1 s steps (step_time), as NeuPAN's receding horizon
        x, y = state[0, 0], state[1, 0]
        states = [np.array([[x + 0.1 * i * vx], [y + 0.1 * i * vy], [0.0]]) for i in range(11)]
        return np.array([[self.velocity[0]], [self.velocity[1]]]), {
            'opt_state_list': states,
            'stop': self.stop,
        }


@pytest.fixture
def planner(monkeypatch):
    fake = Planner()
    monkeypatch.setattr(module, 'build_planner', lambda cfg, lim: fake)
    return fake


def tick(controller, x=0.0, yaw=0.0, speed=0.4, dt=0.1, points=None, y=0.0):
    pose = Pose2D(x, y, yaw)
    points = np.zeros((0, 2)) if points is None else np.asarray(points, dtype=float)
    request = TrackRequest(straight_route(8.0), x, pose, speed, dt, 0.0, obstacles=points)
    return controller.update(request)


def test_registered_as_neupan_and_installed_as_its_entry_point():
    assert CONTROLLERS.get('neupan') is NeuPANController
    found = [e for e in entry_points('dharma.controllers') if e.name == 'neupan']
    if not found:
        pytest.skip('dharma_neupan is not installed here (the source tree only)')
    assert found[0].load() is NeuPANController


def test_the_parameters_build_with_their_defaults_and_refuse_d_min_above_d_max():
    assert build(NeuPANConfig, {}, 'neupan.') == NeuPANConfig()
    with pytest.raises(ConfigError, match=r'neupan\.d_min must not exceed d_max'):
        build(NeuPANConfig, {'neupan.d_min': 0.5, 'neupan.d_max': 0.2}, 'neupan.')


def test_without_neupan_it_is_not_offered_and_does_not_build(monkeypatch):
    monkeypatch.setattr(module, 'missing_libraries', lambda: ['neupan', 'torch'])
    assert NeuPANController.unavailable().startswith('missing Python packages: neupan, torch')
    monkeypatch.setitem(sys.modules, 'neupan', None)  # import neupan fails
    assert load_neupan() is None
    with pytest.raises(RuntimeError, match='NeuPAN is not usable here'):
        build_planner(NeuPANConfig(), S10)


def test_the_packaged_model_resolves_and_fits_the_s10_only():
    path = checkpoint_path('')
    assert path.endswith(os.path.join('models', 's10_dune.pth')) and os.path.isfile(path)
    check_body(path, S10)
    with pytest.raises(ValueError, match='train a model for this body'):
        check_body(path, replace(S10, half_width=0.3))
    assert checkpoint_path('/models/other.pth') == '/models/other.pth'


def test_a_diff_robot_is_refused(planner):
    with pytest.raises(ValueError, match='omni'):
        NeuPANController(NeuPANConfig(), replace(S10, max_vy=0.0))


def test_it_drives_the_planned_velocity_in_the_body_frame(planner):
    controller = NeuPANController(NeuPANConfig(), S10)
    command = tick(controller, yaw=0.2, points=[[1.0, 0.5]])
    c, s = math.cos(0.2), math.sin(0.2)
    assert command.vx == pytest.approx(c * 0.3 + s * 0.1)
    assert command.vy == pytest.approx(-s * 0.3 + c * 0.1)
    assert command.wz == pytest.approx(-0.2 * 1.5)  # kp_yaw toward the route's heading
    assert planner.points[0].shape == (2, 1)  # the point in the map frame, as NeuPAN takes it
    assert np.allclose(planner.points[0][:, 0], [c * 1.0 - s * 0.5, s * 1.0 + c * 0.5])
    gap = math.hypot(1.0 - 0.42, 0.5 - 0.23)  # to the body's front left corner
    assert controller.status['ok']
    assert controller.status['min_distance'] == pytest.approx(gap, abs=1e-3)
    assert controller.planned.shape == (11, 2) and planner.speed == 0.4
    assert controller.status['lane'] == 0.0


def test_the_follower_speed_caps_only_the_part_along_the_route(planner):
    """A swerve comes on top of the speed: capping the total shrank it (field 2026-12-09)."""
    controller = NeuPANController(NeuPANConfig(), S10)
    planner.velocity = (0.62, 0.66)  # onto a lane on the left at the follower's 0.8 m/s
    command = tick(controller, speed=0.8)
    assert command.vy == pytest.approx(S10.max_vy), "the robot's sideways limit, on its own"
    assert command.vx == pytest.approx(0.62), 'the forward part kept (0.38 when scaled with it)'
    planner.velocity = (0.8, 0.1)  # faster than the follower along the route
    command = tick(controller, dt=0.2)
    assert (command.vx, command.vy) == pytest.approx((0.4, 0.05)), 'scaled: the same path'
    planner.velocity = (0.62, 0.66)
    command = tick(controller, yaw=math.pi / 2, speed=0.8, dt=0.2)  # the body across the route
    assert command.vy == pytest.approx(-S10.max_vy), 'in the body frame: within its limits'
    assert command.vx / command.vy == pytest.approx(0.4 / -0.62), 'there direction kept'


def test_between_solves_it_drives_the_plan_and_is_pulled_back_onto_it(planner):
    controller = NeuPANController(NeuPANConfig(solve_period=0.2), S10)
    tick(controller, dt=0.1)  # solves: the plan runs at (0.3, 0.1) from x = 0
    command = tick(controller, dt=0.1)  # 0.1 s on, the robot still at x = 0: behind its plan
    gain = NeuPANConfig().plan_gain
    assert len(planner.points) == 1, 'no new solve'
    assert command.vx == pytest.approx(0.3 + gain * 0.03)
    assert command.vy == pytest.approx(0.1 + gain * 0.01)
    controller = NeuPANController(NeuPANConfig(solve_period=0.2, plan_gain=0.0), S10)
    tick(controller, dt=0.1)
    command = tick(controller, dt=0.1)
    assert (command.vx, command.vy) == pytest.approx((0.3, 0.1)), "the plan's velocity only"


def test_after_a_pause_it_solves_anew_not_back_toward_the_old_plan(planner):
    """Its clock stood still while not driven: the old plan pulled the robot back sideways."""
    controller = NeuPANController(NeuPANConfig(solve_period=0.2), S10)
    planner.velocity = (0.8, 0.0)
    tick(controller, x=2.0, speed=0.8)  # solves at (2, 0)
    controller.idle(3.0)  # paused; moved 0.6 m to the right meanwhile (REMOTE)
    command = tick(controller, x=2.0, y=-0.6, speed=0.8, dt=0.05)
    assert len(planner.points) == 2, 'a new solve'
    assert (command.vx, command.vy) == pytest.approx((0.8, 0.0))
    controller.idle(0.05)  # one tick held: the plan goes on at its time, no solve
    tick(controller, x=2.1, y=-0.6, speed=0.8, dt=0.05)
    assert len(planner.points) == 2


def test_it_never_backs_off_along_the_route(planner):
    controller = NeuPANController(NeuPANConfig(), S10)
    planner.velocity = (-0.2, 0.1)
    command = tick(controller)
    assert command.vx == pytest.approx(0.0) and command.vy == pytest.approx(0.1)
    assert np.all(planner.cur_vel_array == 0.0)  # its next solve starts from standing
    assert no_retreat(-0.2, 0.0, 0.0, 0.05) == pytest.approx((-0.05, 0.0))


def test_a_failed_or_stopped_solve_holds_the_robot(planner):
    controller = NeuPANController(NeuPANConfig(), S10)
    planner.fail = True
    command = tick(controller)
    assert (command.vx, command.vy) == (0.0, 0.0) and controller.status['ok'] is False
    assert controller.planned is None
    planner.fail, planner.stop = False, True
    command = tick(controller, dt=0.2)
    assert (command.vx, command.vy) == (0.0, 0.0) and controller.status['ok'] is False


def test_it_solves_at_most_every_solve_period_and_not_while_held(planner):
    controller = NeuPANController(NeuPANConfig(solve_period=0.1), S10)
    for _ in range(3):
        tick(controller, dt=0.05)
    assert len(planner.points) == 2
    command = tick(controller, dt=0.05, speed=0.0)  # held by the follower
    assert (command.vx, command.vy) == (0.0, 0.0) and len(planner.points) == 2
    held = tick(controller, yaw=-0.3, dt=0.05, speed=0.0)  # a turn in place onto the route
    assert controller.heading_error == pytest.approx(0.3)  # the follower raises it toward it
    assert held.wz == pytest.approx(NeuPANConfig().kp_yaw * 0.3)
    controller.reset()
    assert planner.resets == 1 and controller.planned is None


def test_the_initial_path_runs_from_the_robot_on_in_its_lane():
    config = NeuPANConfig()
    pose = Pose2D(2.0, 0.0, 0.0)
    request = TrackRequest(straight_route(8.0), 2.0, pose, 0.4, 0.1, 0.0)
    stations, xy, yaw = route_samples(request, config)
    assert stations[0] == pytest.approx(1.0) and stations[-1] == pytest.approx(8.0)
    path = initial_path(stations, xy, yaw, 0.5, 2.0)
    assert path[0][:, 0] == pytest.approx([2.0, 0.5, 0.0, 1.0])
    assert path[-1][:, 0] == pytest.approx([8.0, 0.5, 0.0, 1.0])
