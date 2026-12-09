"""Docking at the charging point: going (planner or straight legs), aligning, refusals, cancel."""

from __future__ import annotations

from dataclasses import replace
import math

from point_rig import BASE, POINT, S10, PointRig, charging_point
import pytest

from dharma_navigation.core.config.docking import DockingConfig
from dharma_navigation.core.docking.point_inputs import LocView, SiteView
from dharma_navigation.core.docking.state import D
from dharma_navigation.core.follower.state import FollowerState as F
from dharma_navigation.core.planning.session import PlannerState as P
from dharma_utils.config import ConfigError, build
from dharma_utils.math import Pose2D

START = Pose2D(0.0, 0.0, 0.0)


def at_point(rig: PointRig, tolerance: float = 0.05) -> bool:
    yaw = abs(math.remainder(rig.pose.yaw - POINT.yaw, 2.0 * math.pi))
    return rig.pose.distance(POINT) < tolerance and yaw <= math.radians(5.0)


def test_straight_legs_through_the_staging_pose_then_the_robots_program_charges():
    """P1: no map: one path through the staging pose, no turn needed, the program docks."""
    rig = PointRig(START)
    ok, message = rig.dock()
    assert ok and message == 'docking started: going to the charging point (4.1 m)'
    decision = rig.until_state(D.DOCKED, D.FAILED)
    assert decision.report.state is D.DOCKED, decision.report.message
    assert decision.report.message == 'docked: charging' and decision.report.charging
    assert rig.states() == [D.GOING, D.ALIGNING, D.PROGRAM, D.DOCKED]
    assert rig.calls == ['set_path', 'start'] and rig.hooks == ['start_charge']
    path = rig.paths[0]
    assert (path[-1].x, path[-1].y, path[-1].yaw) == (POINT.x, POINT.y, POINT.yaw)
    assert any(abs(p.x - 4.0) < 1e-6 and abs(p.y) < 1e-6 for p in path)  # the staging pose
    assert all(math.hypot(b.x - a.x, b.y - a.y) <= 0.1 + 1e-9 for a, b in zip(path, path[1:]))
    assert at_point(rig) and rig.commands == []  # navigation drove, docking sent nothing
    assert decision.report.mode == 'charging_point' and decision.report.charge_state == 'charging'


def test_with_a_map_the_planner_drives_to_the_staging_pose_first():
    rig = PointRig(START, has_map=True)
    assert rig.dock()[0]
    decision = rig.until_state(D.DOCKED, D.FAILED)
    assert decision.report.state is D.DOCKED, decision.report.message
    assert rig.calls == ['go_to', 'set_path', 'start']
    assert rig.goal.distance(Pose2D(4.0, 0.0)) < 1e-9 and abs(rig.goal.yaw - POINT.yaw) < 1e-9
    assert len(rig.paths[0]) == 11  # the last metre, straight along the point heading


def test_misaligned_arrival_turns_in_place_then_settles():
    """P2: the turn is pure yaw between the rate limits; one zero; silence before the hooks."""
    rig = PointRig(START)
    rig.end_yaw_error = math.radians(40.0)
    assert rig.dock()[0]
    decision = rig.until_state(D.PROGRAM, D.FAILED, seconds=60.0)
    assert decision.report.state is D.PROGRAM, decision.report.message
    cp = rig.config.charging_point
    turning = [c for state, c in rig.commands if state is D.ALIGNING and c.wz != 0.0]
    assert turning and all(c.vx == c.vy == 0.0 for c in turning)
    assert all(cp.min_yaw_rate - 1e-9 <= abs(c.wz) <= cp.max_yaw_rate + 1e-9 for c in turning)
    assert all(c.wz < 0.0 for c in turning)  # robot left of the heading: turn right
    zeros = [c for state, c in rig.commands if c.wz == c.vx == c.vy == 0.0]
    assert len(zeros) == 1  # one zero ends the turn
    last = max(i for i, d in enumerate(rig.decisions) if d.command is not None)
    hooks = next(i for i, d in enumerate(rig.decisions) if d.hooks is not None)
    assert (hooks - last) * 0.05 >= cp.settle_sec - 1e-6  # silence before the robot's program
    assert abs(math.remainder(rig.pose.yaw - POINT.yaw, 2 * math.pi)) <= math.radians(5.0)


def test_at_the_point_already_it_stops_navigation_and_aligns():
    rig = PointRig(Pose2D(POINT.x + 0.1, POINT.y, 0.0))
    rig.planner = P.FOLLOWING  # someone else's goal
    ok, message = rig.dock()
    assert ok and message == 'docking started: aligning at the charging point'
    assert rig.until_state(D.PROGRAM, D.FAILED).report.state is D.PROGRAM
    assert rig.calls == ['stop', 'cancel_plan']


def test_an_active_planner_goal_is_cancelled_before_the_straight_legs():
    rig = PointRig(START)
    rig.planner, rig.goal, rig.nav = P.FOLLOWING, Pose2D(9.0, 9.0), F.FOLLOWING
    assert rig.dock()[0]
    rig.run(0.5)
    assert rig.calls == ['cancel_plan'] and rig.docking.step == 'cleared'
    assert rig.until_state(D.ALIGNING, D.FAILED).report.state is D.ALIGNING
    assert rig.calls == ['cancel_plan', 'set_path', 'start']


def test_a_robot_without_a_charging_program_is_docked_when_aligned():
    """M20: no start_charge hooks, no charge_state: docked at the point."""
    rig = PointRig(START, config=BASE)
    rig.reports_word = False
    assert rig.dock()[0]
    decision = rig.until_state(D.DOCKED, D.FAILED)
    assert decision.report.message == 'at the charging point' and rig.hooks == []
    assert decision.report.charge_state == ''
    assert rig.undock()[0]
    assert rig.until_state(D.IDLE, D.FAILED).report.message == 'undocked'


def charging_word(rig):
    rig.program.run(-1.0, [(0.0, 'charging')])


def cable_word(rig):
    rig.program.run(-1.0, [(0.0, 'line_charging')])


@pytest.mark.parametrize(
    ('setup', 'answer'),
    [
        (lambda r: setattr(r, 'estop', True), 'e-stop engaged: release it first'),
        (lambda r: setattr(r, 'remote', True), 'REMOTE mode: switch to AUTO first'),
        (lambda r: setattr(r, 'site', replace(r.site, mapping=True)),
         'mapping runs: stop mapping first'),
        (lambda r: setattr(r, 'loc', None), 'not localized: no localization/status'),
        (lambda r: setattr(r, 'loc', LocView(False, 'none')), 'not localized: none'),
        (lambda r: setattr(r, 'pose_age', 2.5), 'not localized: no localization/pose for 2.5 s'),
        (charging_word, 'the robot reports charge_state charging: dock_stop first'),
        (cable_word, 'the robot charges by cable (charge_state line_charging): unplug it first'),
    ],
)  # fmt: skip
def test_refusals(setup, answer):
    rig = PointRig(START)
    setup(rig)
    rig.program.tick(0.0)
    assert rig.dock() == (False, answer)
    assert rig.docking.state is D.IDLE and rig.run(0.5).calls == ()


def test_refusal_of_the_site_comes_after_estop_and_remote():
    rig = PointRig(START)
    rig.site = SiteView('lobby', False, False, None)
    assert rig.dock('site lobby has no charging point: mark_dock sets it') == (
        False, 'site lobby has no charging point: mark_dock sets it')  # fmt: skip
    rig.remote = True
    assert rig.dock('x')[1] == 'REMOTE mode: switch to AUTO first'


def test_straight_legs_longer_than_direct_max_distance_are_refused():
    rig = PointRig(Pose2D(-20.0, 0.0, 0.0))
    ok, message = rig.dock()
    assert not ok and message.startswith('the charging point is 25.0 m away: without a map')
    assert 'charging_point.direct_max_distance' in message
    assert PointRig(Pose2D(-20.0, 0.0, 0.0), has_map=True).dock()[0]  # the planner plans


def test_busy_answers_name_what_stops_it():
    rig = PointRig(START)
    assert rig.dock()[0]
    assert rig.dock() == (False, 'busy (GOING): dock_cancel first')
    assert rig.undock() == (False, 'docking drives to the charging point: dock_cancel stops it')
    rig.until_state(D.PROGRAM)
    assert rig.dock() == (False, 'busy (PROGRAM): dock_stop stops the charging program')
    rig.until_state(D.DOCKED)
    assert rig.dock() == (False, 'docked: dock_stop first')


def test_cancel_while_going_stops_navigation():
    rig = PointRig(START)
    rig.dock()
    rig.run(1.0)
    reason = 'cancelled by docking/cancel'
    assert rig.docking.cancel(reason) == (True, reason)
    rig.run(0.2)
    assert rig.calls[-1] == 'stop' and rig.nav is F.INACTIVE
    assert rig.decisions[-1].report.state is D.IDLE and rig.commands == []


def test_a_late_start_after_cancel_is_stopped_again():
    rig = PointRig(START)
    rig.dock()
    rig.tick()  # set_path out
    rig.tick()  # its answer in, start out
    assert rig.calls == ['set_path', 'start']
    rig.docking.cancel()
    rig.run(0.2)  # the start answer arrives after the cancel
    assert rig.calls == ['set_path', 'start', 'stop', 'stop']


@pytest.mark.parametrize(
    ('event', 'reason', 'stops'),
    [
        (lambda r: setattr(r, 'estop', True), 'e-stop engaged', True),
        (lambda r: setattr(r, 'remote', True), 'operator took over (REMOTE)', True),
        (lambda r: setattr(r, 'site', replace(r.site, name='hall')), 'the site changed', True),
        (lambda r: setattr(r, 'nav', F.INACTIVE), 'navigation was stopped', False),
        (lambda r: (setattr(r, 'nav', F.FAILED), setattr(r, 'nav_message', 'blocked')),
         'navigation: blocked', False),
        (lambda r: setattr(r, 'route', r.route[:3]), 'navigation was given another route', False),
    ],
)  # fmt: skip
def test_going_ends_in_failed(event, reason, stops):
    rig = PointRig(START)
    rig.dock()
    rig.run(1.0)
    calls = len(rig.calls)
    event(rig)
    decision = rig.until_state(D.FAILED, seconds=2.0)
    assert decision.report.message == reason
    assert ('stop' in rig.calls[calls:]) is stops


def test_going_takes_too_long():
    rig = PointRig(START, config=charging_point(S10, going_timeout_sec=10.0))
    rig.dock()
    rig.run(0.5)
    rig.pauses, rig.moves = ('operator',), False
    assert 'paused: operator' in rig.run(1.0).report.message
    decision = rig.until_state(D.FAILED, seconds=15.0)
    assert decision.report.message == 'going took longer than 10 s' and rig.calls[-1] == 'stop'


def test_a_refused_path_or_planner_fails_with_its_message():
    rig = PointRig(START)
    rig.call_answers['set_path'] = (False, 'route from docking refused: short')
    rig.dock()
    decision = rig.until_state(D.FAILED, seconds=2.0)
    assert decision.report.message == 'navigation: route from docking refused: short'
    rig = PointRig(START, has_map=True)
    rig.dock()
    rig.run(0.5)
    rig.planner, rig.planner_message, rig.nav = P.FAILED, 'no path to the goal', F.INACTIVE
    assert rig.until_state(D.FAILED, seconds=2.0).report.message == 'planner: no path to the goal'
    rig = PointRig(START, has_map=True)
    rig.dock()
    rig.run(0.5)
    rig.goal = Pose2D(9.0, 9.0)
    assert rig.until_state(D.FAILED, seconds=2.0).report.message == (
        'the planner was given another goal')  # fmt: skip
    assert 'cancel_plan' not in rig.calls  # someone else's goal stays


def test_navigation_that_never_starts_fails_after_call_timeout():
    rig = PointRig(START, config=charging_point(S10, call_timeout_sec=2.0))
    rig.on_start = lambda payload: None  # start hooks that never finish
    rig.nav_message = 'route of 52 points'
    rig.dock()
    decision = rig.until_state(D.FAILED, seconds=5.0)
    assert decision.report.message == 'navigation did not start: route of 52 points'


def test_navigation_ending_away_from_the_point_fails():
    rig = PointRig(START)
    rig.dock()
    rig.run(1.0)
    rig.route[-1] = replace(rig.route[-1], x=POINT.x - 0.6)
    decision = rig.until_state(D.FAILED, D.ALIGNING)
    assert decision.report.message == (
        'navigation ended 0.60 m from the charging point (position_tolerance 0.25 m)')  # fmt: skip


def test_aligning_holds_neutral_while_disarmed_and_fails_on_a_stall():
    rig = PointRig(START)
    rig.end_yaw_error = math.radians(60.0)
    rig.dock()
    rig.until_state(D.ALIGNING)
    rig.armed = False
    rig.run(2.0)
    report = rig.decisions[-1].report
    assert report.pause_reasons == ('disarmed',)
    assert all(c.wz == 0.0 for _, c in rig.commands)  # neutral only
    rig.armed, rig.moves = True, False
    decision = rig.until_state(D.FAILED, seconds=10.0)
    assert decision.report.message == 'held: commanded to turn but not turning (control field?)'
    assert decision.command is not None and decision.command.wz == 0.0  # one zero


def test_aligning_fails_on_estop_with_one_zero_while_turning():
    rig = PointRig(START)
    rig.end_yaw_error = math.radians(60.0)
    rig.dock()
    rig.run(30.0, lambda d: d.command is not None and d.command.wz != 0.0)
    rig.estop = True
    decision = rig.tick()
    assert decision.report.state is D.FAILED and decision.report.message == 'e-stop engaged'
    assert decision.command is not None and decision.command.wz == 0.0
    assert rig.tick().command is None


def test_stale_pose_while_aligning_fails_and_cancel_answers():
    rig = PointRig(START)
    rig.dock()
    rig.until_state(D.ALIGNING)
    rig.pose_age = 3.0
    decision = rig.until_state(D.FAILED, seconds=1.0)
    assert decision.report.message == 'not localized: no localization/pose for 3.0 s'
    assert rig.docking.cancel() == (True, 'cancelled')


def test_config_validation():
    rates = {'charging_point.min_yaw_rate': 0.5, 'charging_point.max_yaw_rate': 0.3}
    with pytest.raises(ConfigError, match=r'charging_point\.min_yaw_rate'):
        build(DockingConfig, rates)
    with pytest.raises(ConfigError, match='mode'):
        build(DockingConfig, {'mode': 'waypoint'})
    assert build(DockingConfig, {'mode': 'charging_point'}).mode == 'charging_point'
    # below 0.5 Hz the bridge's state.docking (docking.status_timeout_sec 3 s) would drop out
    with pytest.raises(ConfigError, match='status_hz'):
        build(DockingConfig, {'status_hz': 0.3})
    assert build(DockingConfig, {'status_hz': 0.5}).status_hz == 0.5
