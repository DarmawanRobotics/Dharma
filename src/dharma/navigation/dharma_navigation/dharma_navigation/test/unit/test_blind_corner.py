"""AUTO corners with blind sectors (option b): an omni robot turns only in place at corners."""

from __future__ import annotations

import math

from rig import Rig, S, person
from sim import noisy_route, route_of
from test_blind_margin import REAR, round_the_corner

from dharma_navigation.core.avoidance import AvoidanceOut
from dharma_navigation.core.config.blind import BlindConfig
from dharma_navigation.core.config.follower import FollowerConfig
from dharma_utils.math import Pose2D

L_ROUTE = [(0, 0), (3, 0), (3, 3)]


def translations(rig: Rig) -> list[tuple[float, float]]:
    """Return (direction in the body frame, turn) in rad of every tick that translated."""
    out = []
    for before, _, after in rig.trace:
        local = before.inverse() @ after
        if math.hypot(local.x, local.y) > 1e-4:
            out.append((math.atan2(local.y, local.x), local.yaw))
    return out


def test_with_a_blind_rear_a_holonomic_robot_turns_only_in_place_at_the_corner():
    """It drives the first leg to the corner facing along it, turns there, then drives on."""
    rig = round_the_corner(BlindConfig().turn_margin_m)
    assert rig.state is S.GOAL_REACHED, rig.decisions[-1].report.message
    moves = translations(rig)
    sideways = max(abs(direction) for direction, _ in moves)
    assert sideways < math.radians(15.0), math.degrees(sideways)  # the front leads every move
    turned = sum(abs(turn) for _, turn in moves)
    assert turned < math.radians(10.0), math.degrees(turned)  # the quarter turn is made in place


def test_with_a_full_scan_a_holonomic_robot_still_turns_while_it_drives_round_the_corner():
    rig = round_the_corner(BlindConfig().turn_margin_m, unseen=None)
    assert rig.state is S.GOAL_REACHED, rig.decisions[-1].report.message
    assert sum(abs(turn) for _, turn in translations(rig)) > math.radians(45.0)


def test_at_a_corner_path_shift_takes_no_direction_without_data_for_an_obstacle():
    """At the corner of the L route the blind rear neither narrows the lane nor slows the robot."""
    route = route_of(noisy_route(L_ROUTE, noise=0.0))
    config = FollowerConfig(require_localization=False)
    rig = Rig(route, config, controller='holonomic', pose=Pose2D(3.0, 0.02, math.pi / 2.0))
    assert rig.follower.start(rig.pose)[0]
    tracker = rig.follower.tracker
    rig.sectors = 72
    full = tracker.step(rig.pose, rig.scan(), None, 0.0, rig.dt, False, True)
    tracker.shift.reset()
    rig.unseen = REAR
    blind = tracker.step(rig.pose, rig.scan(), None, 0.0, rig.dt, False, True, seen_only=True)
    assert full.speed > 0.0
    assert blind.speed == full.speed
    assert blind.shift.target == full.shift.target


def test_near_a_corner_reactive_avoidance_without_a_gap_stops_the_translation():
    """With velocity_scale 0 the drive to the corner does not translate, blind rear or not."""
    route = route_of(noisy_route(L_ROUTE, noise=0.0))
    config = FollowerConfig(require_localization=False, avoidance_mode='reactive')
    start = Pose2D(2.6, 0.0, 0.0)
    rig = Rig(route, config, controller='holonomic', pose=start)
    rig.sectors, rig.unseen = 72, REAR
    rig.avoidance = AvoidanceOut(velocity_scale=0.0)
    assert rig.follower.start(rig.pose)[0]
    rig.run(2.0)
    assert math.hypot(rig.pose.x - start.x, rig.pose.y - start.y) < 0.01, rig.pose


def test_away_from_corners_path_shift_still_counts_the_unseen_points():
    """On a straight leg it commits to no offset the guard refuses for a blind rear edge."""
    route = route_of(noisy_route(L_ROUTE, noise=0.0))
    rig = Rig(route, FollowerConfig(require_localization=False), controller='holonomic')
    rig.sectors, rig.unseen = 72, REAR
    rig.obstacles = person(1.5, 0.15, r=0.15)
    assert rig.follower.start(rig.pose)[0]
    offsets, messages = [], []
    for _ in range(int(6.0 / rig.dt)):
        messages.append(rig.tick().report.message)
        offsets.append(abs(rig.follower.tracker.offset))
    assert max(offsets) < 0.05, max(offsets)
    assert not any('obstacle 0.00 m ahead' in message for message in messages), messages[-1]


def detour_held(unseen, monkeypatch) -> bool:
    """Tick once within reach of the corner of the L route; return whether detours are held."""
    route = route_of(noisy_route(L_ROUTE, noise=0.0))
    config = FollowerConfig(require_localization=False)
    rig = Rig(route, config, controller='holonomic', pose=Pose2D(2.6, 0.0, 0.0))
    rig.sectors, rig.unseen = 72, unseen
    assert rig.follower.start(rig.pose)[0]
    held, step = [], rig.follower._detour_step

    def spy(inputs, pose, s, lateral, hold):
        held.append(hold)
        return step(inputs, pose, s, lateral, hold)

    monkeypatch.setattr(rig.follower, '_detour_step', spy)
    rig.tick()
    return held == [True]


def test_within_the_corner_reach_a_blind_robot_starts_no_detour(monkeypatch):
    """The corner rule holds it on the route: no detour starts there, it waits or replans."""
    assert detour_held(REAR, monkeypatch)
    assert not detour_held(None, monkeypatch)  # with a full scan a detour may start there
