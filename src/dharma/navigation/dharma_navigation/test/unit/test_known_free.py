"""Known-free rule in the follower: guard, slides, emergency, heading, measured motion."""

from __future__ import annotations

from dataclasses import replace
import math

import numpy as np
import pytest
from rig import Rig
from sim import route_of, straight_route

from dharma_navigation.core.config.follower import FollowerConfig, SafetyConfig
from dharma_navigation.core.controllers import CONTROLLERS, ControllerLimits
from dharma_navigation.core.controllers.base import Command, TrackRequest
from dharma_navigation.core.controllers.holonomic import HolonomicConfig
from dharma_navigation.core.follower.command import CommandShaper
from dharma_navigation.core.follower.guard import MotionGuard
from dharma_navigation.core.follower.state import ScanInput
from dharma_utils.math import Pose2D
from dharma_utils.robot import Footprint, Limits, RobotProfile
from dharma_utils.safety import KnownFreeConfig, UnseenSpace

S10 = RobotProfile(
    footprint=Footprint(front=0.42, rear=0.42, half_width=0.21),
    limits=Limits(max_vx=0.8, max_vy=0.4, max_wz=1.0, max_decel=0.5, max_yaw_accel=0.5,
                  reaction_time=0.5),
)  # fmt: skip
KF = KnownFreeConfig(enabled=True)
N = 360
INC = 2.0 * math.pi / N
THETA = -math.pi + (np.arange(N) + 0.5) * INC
SLAB = np.where(np.abs(np.cos(THETA)) * 0.5 < 0.267, 0.05, 5.0)
SPACE = UnseenSpace.of(S10.footprint, -math.pi, INC, SLAB, 5.0)
NO_POINTS = np.zeros((0, 2))
ROUTE = route_of(straight_route(0.0, 10.0))


def scan(points=NO_POINTS, unknown=SPACE) -> ScanInput:
    return ScanInput(np.asarray(points, float).reshape(-1, 2), False, 0.0, unknown=unknown)


def guard(**safety) -> MotionGuard:
    return MotionGuard(S10, SafetyConfig(**safety), known_free=KF)


def test_the_guard_caps_slides_into_unseen_space_and_slows_turns():
    g = guard()
    assert g.scan_limit(Command(0.0, 0.4, 0.0), scan()).command.vy == pytest.approx(0.3)
    assert g.scan_limit(Command(0.7, 0.0, 0.0), scan()).command == Command(0.7, 0.0, 0.0)
    turn = g.scan_limit(Command(0.0, 0.0, 0.8), scan()).command.wz
    assert 0.0 < turn < 0.4
    assert g.scan_limit(Command(0.0, 0.4, 0.8), scan(unknown=None)).command.vy == 0.4


def test_the_measured_motion_stops_a_command_that_pushes_it_on():
    wall = [(0.75, y) for y in np.linspace(-0.5, 0.5, 21)]  # 0.33 m ahead of the front edge
    slide, coasting = Command(0.1, 0.3, 0.0), Command(0.6, 0.0, 0.0)
    plain = guard().scan_limit(slide, scan(wall, None), coasting)
    assert plain.command.speed > 0.0  # off by default: only the command is checked
    checked = guard(check_measured=True).scan_limit(slide, scan(wall, None), coasting)
    assert checked.command.speed == 0.0 and checked.stalled
    away = guard(check_measured=True).scan_limit(
        Command(-0.2, 0.0, 0.0), scan(wall, None), coasting
    )
    assert away.command.vx == pytest.approx(-0.2)


def started_rig(config: FollowerConfig) -> Rig:
    rig = Rig(ROUTE, config, robot=S10)
    assert rig.follower.start(rig.pose)[0]
    rig.tick()
    return rig


def test_path_shift_never_slides_into_unseen_space():
    rig = started_rig(FollowerConfig(require_localization=False, known_free=KF))
    tracker = rig.follower.tracker
    assert not tracker.slides_known(0.0, 0.2, scan())
    seen = UnseenSpace.of(S10.footprint, -math.pi, INC, np.where(SLAB < 1.0, 1.5, 5.0), 5.0)
    assert tracker.slides_known(0.0, 0.2, scan(unknown=seen))
    command = tracker.slide_command(rig.pose, 0.2, 0.05, scan())
    assert command.vy == pytest.approx(0.0)


def test_an_emergency_slide_is_capped_and_kept_out_of_unseen_space():
    shift = replace(FollowerConfig().path_shift, emergency_slide_speed=0.1)
    cfg = FollowerConfig(require_localization=False, known_free=KF, path_shift=shift)
    rig = started_rig(cfg)
    inputs = replace(rig.inputs(), scan=scan(unknown=None))
    assert rig.follower._hold_forward(Command(0.4, 0.3, 0.0), inputs).command.vy == pytest.approx(
        0.1
    )
    inputs = replace(rig.inputs(), scan=scan())
    assert rig.follower._hold_forward(Command(0.4, 0.3, 0.0), inputs).command.vy == 0.0


def test_no_command_above_cruise():
    shaper = CommandShaper(S10, 1.0, cruise=0.5)
    assert shaper.envelope(Command(0.8, 0.0, 0.0)).vx == pytest.approx(0.5)
    out = shaper.envelope(Command(0.4, 0.4, 0.0))
    assert math.hypot(out.vx, out.vy) == pytest.approx(0.5)
    assert CommandShaper(S10, 1.0).envelope(Command(0.8, 0.0, 0.0)).vx == pytest.approx(0.8)


def test_the_heading_turns_toward_a_motion_into_unseen_space():
    limits = ControllerLimits(0.8, 0.4, 1.0)
    cfg = HolonomicConfig(heading_follows_unseen=1.0)
    controller = CONTROLLERS.create('holonomic', cfg, limits)
    request = TrackRequest(ROUTE, 0.0, Pose2D(0.0, 0.0, 0.0), 0.3, 0.05, offset=0.6)
    assert abs(controller.compute(request).wz) < 1e-6  # all seen: along the route
    assert controller.compute(replace(request, unknown=SPACE)).wz > 0.1  # faces left


def test_the_controllers_own_strafe_toward_an_offset_keeps_out_of_unseen_space():
    rig = started_rig(FollowerConfig(require_localization=False, known_free=KF))
    tracker = rig.follower.tracker
    assert tracker.shifting
    tracker.shift.offset = 0.6  # committed to the left; the slab beside the body is unseen
    toward = Command(0.3, 0.25, 0.0)
    assert tracker.keep_known(rig.pose, toward, scan()) == Command(0.3, 0.0, 0.0)
    seen = UnseenSpace.of(S10.footprint, -math.pi, INC, np.where(SLAB < 1.0, 1.5, 5.0), 5.0)
    assert tracker.keep_known(rig.pose, toward, scan(unknown=seen)) == toward
    assert tracker.keep_known(rig.pose, toward, scan(unknown=None)) == toward
    tracker.shift.offset = 0.0  # on the route: tracking corrections are left alone
    assert tracker.keep_known(rig.pose, Command(0.3, 0.02, 0.0), scan()).vy == 0.02


def test_sway_beside_a_wall_never_stops_a_clear_parallel_motion():
    wall = [(x, 0.36) for x in np.linspace(-1.0, 2.0, 61)]  # 0.15 m beside the body
    forward, swaying = Command(0.4, 0.0, 0.0), Command(0.4, 0.04, 0.0)
    out = guard(check_measured=True).scan_limit(forward, scan(wall, None), swaying)
    assert out.command == forward and not out.stalled


def test_creep_toward_an_obstacle_during_a_slide_stops_it():
    ahead = [(0.55, y) for y in np.linspace(-0.6, -0.1, 11)]  # ahead, on the side left behind
    slide, creeping = Command(0.0, 0.3, 0.0), Command(0.08, 0.3, 0.0)
    assert guard().scan_limit(slide, scan(ahead, None), creeping).command == slide
    out = guard(check_measured=True).scan_limit(slide, scan(ahead, None), creeping)
    assert out.command.speed == 0.0 and out.stalled
    narrow = guard(check_measured=True, measured_deadband=0.1)  # within the dead-band: kept
    assert narrow.scan_limit(slide, scan(ahead, None), creeping).command == slide


def test_a_live_cruise_change_reaches_the_hard_cap():
    rig = started_rig(FollowerConfig(require_localization=False))
    assert rig.follower.shaper.cruise == pytest.approx(0.4)
    speed = replace(rig.follower.config.speed, cruise=0.7)
    rig.follower.configure(replace(rig.follower.config, speed=speed))
    assert rig.follower.shaper.cruise == pytest.approx(0.7)
    assert rig.follower.shaper.envelope(Command(0.7, 0.0, 0.0)).vx == pytest.approx(0.7)
