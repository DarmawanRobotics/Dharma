"""AUTO with partial coverage: only sectors without data in the direction of motion stop it."""

from __future__ import annotations

import math

import numpy as np
import pytest
from rig import ROBOT, Rig, S, darken, is_zero, sector_scan
from sim import noisy_route, route_of, straight_route

from dharma_navigation.core.config.follower import FollowerConfig, SafetyConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.guard import MotionGuard
from dharma_navigation.core.follower.state import ScanInput
from dharma_navigation.core.scan import SectorScanData
from dharma_utils.safety import BlindConfig

REAR = (135.0, 225.0)  # a 270 deg scanner sees everything but the rear quarter
GUARD = MotionGuard(ROBOT, SafetyConfig())
STRICT = MotionGuard(ROBOT, SafetyConfig(), 0.0)  # no turn may swing the body into a blind sector


def scan_input(unseen, sectors: int = 72) -> ScanInput:
    """The follower's scan input with the sectors between unseen = (from, to) deg blind."""
    data = darken(sector_scan(np.zeros((0, 2)), sectors), *unseen)
    view = data.view(ROBOT.footprint, GUARD.reach())
    return ScanInput.of(view, not view.seen, 0.0)


def guarded(command: Command, unseen, guard: MotionGuard = GUARD) -> Command:
    return guard.scan_limit(command, scan_input(unseen)).command


def follow(unseen, seconds: float = 3.0) -> Rig:
    rig = Rig(route_of(straight_route(0.0, 10.0)), FollowerConfig(require_localization=False))
    rig.sectors, rig.unseen = 72, unseen
    assert rig.follower.start(rig.pose)[0]
    rig.run(seconds)
    return rig


def test_darken_marks_the_sectors_in_the_range_blind():
    data = darken(sector_scan(np.zeros((0, 2)), 8), 90.0, 270.0)
    centres = np.degrees(data.angles) % 360.0
    assert list(np.isnan(data.ranges)) == list((centres > 90.0) & (centres < 270.0))


def test_a_blind_rear_lets_auto_drive_forward():
    """270 deg scanner: the unseen rear never lies ahead, so AUTO follows a straight route."""
    rig = follow(REAR)
    assert rig.state is S.FOLLOWING, rig.decisions[-1].report.message
    assert rig.commands[-1].vx > 0.1 and rig.pose.x > 0.5


def test_a_forward_arc_away_from_a_blind_rear_keeps_its_turn():
    """The rear corners swing toward the blind rear, but the braking arc never reaches it."""
    arc = Command(0.5, 0.0, 0.3)
    kept = guarded(arc, REAR)
    assert kept.wz > 0.0
    assert kept.wz / kept.vx == pytest.approx(arc.wz / arc.vx)


@pytest.mark.parametrize('controller', ['holonomic', 'pure_pursuit'])
def test_a_blind_rear_never_leaves_a_route_with_a_corner(controller):
    """The turn the route needs is never dropped while the robot drives on off the route."""
    route = route_of(noisy_route([(0, 0), (3, 0), (3, 3)], noise=0.0))
    config = FollowerConfig(require_localization=False, blind=BlindConfig(turn_margin_m=0.0))
    rig = Rig(route, config, controller=controller)
    rig.sectors, rig.unseen = 72, REAR
    assert rig.follower.start(rig.pose)[0]
    worst = 0.0
    for _ in range(int(40.0 / rig.dt)):
        state = rig.tick().report.state
        worst = max(worst, float(np.min(np.hypot(*(route.xy - (rig.pose.x, rig.pose.y)).T))))
        if state in (S.GOAL_REACHED, S.OFF_PATH, S.BLOCKED):
            break
    assert rig.state in (S.GOAL_REACHED, S.BLOCKED), rig.decisions[-1].report.message
    assert worst < 0.25
    if controller == 'pure_pursuit':  # it drives the forward arc round the corner
        assert rig.pose.y > 2.5


def test_a_blind_rear_refuses_reversing_only():
    assert guarded(Command(-0.3), REAR).vx == 0.0
    assert guarded(Command(0.3), REAR).vx == pytest.approx(0.3)


def test_a_blind_front_still_stops_auto():
    rig = follow((-45.0, 45.0))
    assert all(c.vx <= 1e-9 for c in rig.commands)
    assert rig.pose.x == pytest.approx(0.0, abs=1e-6)


def test_a_fully_blind_scan_still_stops_auto():
    rig = follow((0.0, 360.0), seconds=1.0)
    assert all(is_zero(c) for c in rig.commands)
    assert 'SCAN_BLIND' in rig.decisions[-1].report.message
    assert scan_input((0.0, 360.0)).blocked


def test_a_scan_that_does_not_cover_the_circle_is_blind_where_it_does_not_look():
    """A 270 deg message without rear sectors: the uncovered rear counts as without data."""
    inc = math.radians(5.0)
    data = SectorScanData.of(math.radians(-135.0), inc, 8.0, np.full(54, 8.0))
    view = data.view(ROBOT.footprint, GUARD.reach())
    scan = ScanInput.of(view, not view.seen, 0.0)
    assert not scan.blocked
    assert GUARD.limit(Command(-0.3), scan.guard_points, False, scan.unseen).command.vx == 0.0
    assert GUARD.limit(Command(0.3), scan.guard_points, False, scan.unseen).command.vx > 0.29


def test_turning_toward_a_blind_sector_is_refused():
    """Front-left blind beyond the corner: turning left sweeps the corner into it, right not."""
    corner = math.degrees(math.atan2(ROBOT.footprint.half_width, ROBOT.footprint.front))
    unseen = (corner + 3.0, corner + 40.0)
    assert guarded(Command(0.0, 0.0, 0.5), unseen, STRICT).wz == 0.0
    assert guarded(Command(0.0, 0.0, -0.5), unseen, STRICT).wz == pytest.approx(-0.5)


def test_an_arc_into_a_blind_sector_is_refused():
    """The swept arc counts: each part alone passes, driving and turning together does not."""
    unseen = (-130.0, -110.0)  # right, behind the axle: reversing to the right swings into it
    arc = Command(-0.6, 0.0, -0.6)
    scan = scan_input(unseen)
    assert GUARD.limit(arc, scan.guard_points, False).command == arc
    assert is_zero(guarded(arc, unseen, STRICT))
    assert guarded(Command(-0.6), unseen, STRICT) == Command(-0.6)  # straight back passes it


def test_an_infinite_range_is_free_and_only_nan_or_blocked_ranges_have_no_data():
    """SectorScan.msg: +inf (or >= range_max) is free, as for the mux; NaN, <= 0 and -inf not."""
    ranges = [math.inf, 2.0, math.nan, 0.0, -math.inf, 5.0, math.inf, math.inf]
    data = SectorScanData.of(-math.pi, 2 * math.pi / 8, 5.0, ranges)
    assert data.blocked().tolist() == [False, False, True, True, True, False, False, False]
    assert data.cleaned().tolist() == [5.0, 2.0, 0.0, 0.0, 0.0, 5.0, 5.0, 5.0]
    assert len(data.unseen_angles()) == 3 * 3  # three rays through each of the 3 blind sectors


def test_a_scan_of_infinite_ranges_is_open_space_not_a_blind_scan():
    data = SectorScanData.of(-math.pi, 2 * math.pi / 72, 8.0, np.full(72, math.inf))
    view = data.view(ROBOT.footprint, GUARD.reach())
    assert view.seen and len(view.unseen) == 0 and len(view.points) == 0
    scan = ScanInput.of(view, not view.seen, 0.0)
    assert GUARD.scan_limit(Command(-0.2, 0.1, 0.5), scan).command == Command(-0.2, 0.1, 0.5)


def test_a_blind_scan_holds_a_release_time_after_it_clears():
    """Someone at the nose covers a head; as the scan clears the robot waits before driving."""
    release = 1.0
    config = FollowerConfig(require_localization=False,
                            safety=SafetyConfig(emergency_release_sec=release))  # fmt: skip
    rig = Rig(route_of(straight_route(0.0, 8.0)), config)
    assert rig.follower.start(rig.pose)[0]
    rig.blind = True
    rig.run(0.5)
    assert all(is_zero(c) for c in rig.commands)
    rig.blind = False
    rig.commands.clear()
    rig.run(release - 0.2)  # still within the release time
    assert all(is_zero(c) for c in rig.commands)
    assert 'SCAN_BLIND' in rig.decisions[-1].report.message
    rig.run(1.0)  # then it drives on
    assert any(c.vx > 0.05 for c in rig.commands)
