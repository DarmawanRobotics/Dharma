"""On the charging pile: the start table, the fix and the records (no ROS)."""

from __future__ import annotations

import math

import pytest

from dharma_localization.core.config import DockConfig
from dharma_localization.core.dock import DockView, Facts, Pile
from dharma_localization.core.dock_plan import (
    Start,
    framed,
    not_docked,
    plan_fix,
    plan_start,
    record_refusal,
    should_record,
    unrecordable,
)
from dharma_localization.core.estimator import State
from dharma_utils.math import Pose2D

CFG = DockConfig(enabled=True, settle_sec=1.0)
HERE = Pose2D(1.0, 2.0, 0.5)  # odom->base on the pile
DOCKED = Pose2D(3.0, -1.0, 1.2)
TOPIC = '/s10/charge_state'
UNSET = object()


def facts(word='charging', alive=True, site='lab', pose=None, tags='lab', odometry='',
          heard=True, view=UNSET) -> Facts:  # fmt: skip
    if view is UNSET:
        view = DockView(site, pose)
    return Facts(view, tags, word, heard, alive, odometry)


def run(pile: Pile, times, given=None, pose=HERE, cfg=CFG) -> list:
    """Step the pile at times with the same facts; return the steps."""
    given = given or facts()
    return [pile.step(t, given, pose, cfg) for t in times]


def start(given, elapsed=0.5, settled=False, left=1.0) -> tuple:
    plan = plan_start(elapsed, 15.0, given, settled, left, TOPIC)
    return plan.action, plan.message


def test_the_start_table():
    wait = Start.WAIT
    assert start(facts(view=None), elapsed=99.0) == (
        wait, 'starting: waiting for site/status (site_manager_node)')  # fmt: skip
    assert start(facts(site='')) == (wait, 'starting: waiting for the site')
    assert start(facts(tags=''), elapsed=99.0) == (
        wait, 'starting: waiting for the tags file of lab')  # fmt: skip
    assert start(facts(pose=DOCKED), settled=True) == (Start.DOCK, '')
    assert start(facts(), settled=True) == (Start.PILE_ORIGIN, '')
    assert start(facts(site='', tags=''), elapsed=20.0, settled=True)[0] is Start.PILE_ORIGIN
    assert start(facts(pose=DOCKED), left=0.4) == (wait, 'starting: settling on the dock (0.4 s)')
    waiting = (wait, f'starting: waiting for charge_state on {TOPIC}')
    assert start(facts(word=None, heard=False)) == waiting
    assert start(facts(alive=False, pose=DOCKED)) == waiting
    away = (Start.NONE, not_docked('lab'))
    assert start(facts(word='idle', pose=DOCKED)) == away
    assert start(facts(word=None, pose=DOCKED)) == away  # a word outside the contract
    for late in (facts(word=None, heard=False, pose=DOCKED), facts(alive=False, pose=DOCKED)):
        assert start(late, elapsed=15.0) == away  # no word, no publisher
    assert start(facts(word='undocking')) == (Start.ODOM_ORIGIN, '')  # leaving: map = odom
    assert start(facts(word='line_charging')) == (Start.ODOM_ORIGIN, '')  # a cable: off the pile
    assert start(facts(word='line_charging', pose=DOCKED)) == away
    assert start(facts(word='idle', site='', tags=''), elapsed=15.0) == (Start.ODOM_ORIGIN, '')
    assert 'lab has a docked pose' in not_docked('lab')


def test_the_pile_is_the_origin_only_of_a_new_site():
    """A site mapped from its start point (a map, a route) and started on a pile: map = odom."""
    held = 'a map, 1 route'
    message = framed('lab', held)
    assert start(facts(view=DockView('lab', None, held)), settled=True) == (Start.FRAMED, message)
    assert message.startswith('map = odom: lab has a map, 1 route but no docked pose, so the pile')
    assert start(facts(view=DockView('lab', DOCKED, held)), settled=True) == (Start.DOCK, '')
    assert start(facts(view=DockView('lab', None, '')), settled=True) == (Start.PILE_ORIGIN, '')
    idle = facts(word='idle', view=DockView('lab', None, held))
    assert start(idle) == (Start.ODOM_ORIGIN, '')  # not charging: its start point, as before
    settling = (Start.WAIT, 'starting: settling on the dock (1.0 s)')
    assert start(facts(view=DockView('lab', None, held)), elapsed=15.0) == settling


@pytest.mark.parametrize('pose', [None, DOCKED])
def test_the_start_never_gives_up_on_a_robot_on_or_entering_its_pile(pose):
    """Charging and not settled yet, docking or error (S10: the dock without current): wait."""
    settling = (Start.WAIT, 'starting: settling on the dock (1.0 s)')
    assert start(facts(pose=pose), elapsed=15.0) == settling  # stale blips, a late settle
    assert start(facts(pose=pose, site='', tags=''), elapsed=15.0) == settling
    for word in ('docking', 'error'):
        message = f'starting: charge_state is {word}: waiting for charging (on the dock) or idle'
        assert start(facts(word=word, pose=pose)) == (Start.WAIT, message)
        assert start(facts(word=word, pose=pose), elapsed=600.0) == (Start.WAIT, message)
    assert start(facts(pose=pose), elapsed=15.0, settled=True)[0] is not Start.WAIT


def test_the_fix_localizes_warns_or_is_refused():
    fix = plan_fix(DOCKED, None, math.inf, math.inf, CFG)
    assert fix.apply and not fix.large and fix.correction_m == 0.0
    small = plan_fix(DOCKED, Pose2D(3.02, -1.0, 1.2), 0.05, 0.01, CFG)
    assert small.apply and not small.large and small.correction_m == pytest.approx(0.02)
    large = plan_fix(DOCKED, Pose2D(3.4, -1.0, 1.2), 0.05, 0.01, CFG)
    assert large.apply and large.large and large.correction_m == pytest.approx(0.4)
    turned = plan_fix(DOCKED, Pose2D(3.0, -1.0, 1.2 + math.radians(5.0)), 0.05, 0.01, CFG)
    assert turned.large and turned.correction_deg == pytest.approx(5.0)
    far = plan_fix(DOCKED, Pose2D(8.0, -1.0, 1.2), 0.05, 0.01, CFG)
    assert not far.apply and (far.limit_m, far.limit_deg) == (3.0, 45.0)
    assert far.refusal('lab').startswith("resting on a dock 5.00 m / 0.0 deg from lab's docked")
    relaxed = plan_fix(DOCKED, Pose2D(8.0, -1.0, 1.2), 2.0, 0.01, CFG)  # drifted: 3 sigma = 6 m
    assert relaxed.apply and relaxed.limit_m == pytest.approx(6.0)
    backwards = plan_fix(DOCKED, Pose2D(3.0, -1.0, 1.2 + math.pi), 0.05, 0.01, CFG)
    assert not backwards.apply and backwards.correction_deg == pytest.approx(180.0)
    unlimited = DockConfig(max_correction_m=0.0, max_correction_deg=0.0)
    anywhere = plan_fix(DOCKED, Pose2D(80.0, 9.0, -1.0), 0.05, 0.01, unlimited)
    assert anywhere.apply and math.isinf(anywhere.limit_m) and math.isinf(anywhere.limit_deg)


def test_a_carried_over_pose_is_re_anchored_however_far():
    """Unverified: moved while the driver was down, or a wrong gap; a rest on the pile fixes it."""
    lost = Pose2D(12.0, -1.0, 1.2 + math.pi)
    carried = plan_fix(DOCKED, lost, 0.12, math.radians(4.0), CFG, 'carried_over')
    assert carried.apply and carried.large and carried.correction_m == pytest.approx(9.0)
    assert math.isinf(carried.limit_m) and math.isinf(carried.limit_deg)
    for source in ('dock', 'pose_estimate', 'origin', 'dock_origin', 'tag:3'):
        assert not plan_fix(DOCKED, lost, 0.12, math.radians(4.0), CFG, source).apply


def settled_stay(given) -> Pile:
    pile = Pile()
    run(pile, (0.0, 1.0), given)
    return pile


def test_the_first_settled_stay_of_a_site_without_a_docked_pose_records_once():
    given = facts()
    pile = settled_stay(given)
    loc = State.LOCALIZED
    assert should_record(given, pile.episode, loc, CFG)
    assert not should_record(given, pile.episode, State.UNCERTAIN, CFG)
    assert not should_record(given, pile.episode, State.NONE, CFG)
    assert not should_record(given, pile.episode, loc, DockConfig(auto_record=False))
    assert not should_record(facts(tags='hall'), pile.episode, loc, CFG)
    assert not should_record(facts(site='', tags=''), pile.episode, loc, CFG)
    pile.episode.recorded = True
    assert not should_record(given, pile.episode, loc, CFG)
    seen = settled_stay(facts(pose=DOCKED))
    assert not should_record(facts(pose=DOCKED), seen.episode, loc, CFG)
    seen.step(1.5, given, HERE, CFG)  # cleared on the pile: this stay saw a pose
    assert not should_record(given, seen.episode, loc, CFG)
    unsettled = Pile()
    run(unsettled, (0.0, 0.5), given)
    assert not should_record(given, unsettled.episode, loc, CFG)


def refusal(given, settled=True, state=State.LOCALIZED, source='pose_estimate', busy=False):
    sigmas = (0.6, math.radians(2.0))
    return record_refusal(given, settled, 0.7, state, source, sigmas, busy)


def test_record_refusals_come_in_order():
    assert refusal(facts(view=None)) == 'no site loaded'
    assert refusal(facts(site='', tags='')) == 'no site loaded'
    assert refusal(facts(tags='hall')) == "the tags file is not lab's yet"
    assert refusal(facts(word='idle')) == 'not on the dock: charge_state is idle'
    assert refusal(facts(alive=False)) == 'not on the dock: charge_state is unknown'
    stale = 'odometry stale: nothing valid on /s10/odom for 0.6 s'
    assert refusal(facts(odometry=stale)) == stale
    assert refusal(facts(), settled=False) == 'settling on the dock: 0.7 s left'
    assert refusal(facts(), state=State.NONE) == 'not localized'
    assert refusal(facts(), state=State.UNCERTAIN) == (
        'localization uncertain (sigma 0.60 m, 2.0 deg): localize first')  # fmt: skip
    circular = 'localized from the docked pose itself: set a pose estimate or show a tag first'
    assert refusal(facts(pose=DOCKED), source='dock') == circular
    assert refusal(facts(), source='dock') == circular  # cleared: it would come back
    assert refusal(facts(), source='carried_over') == (
        'localized from a pose carried over an odometry restart: '
        'set a pose estimate or show a tag first')  # fmt: skip
    assert refusal(facts(pose=DOCKED), busy=True) == 'a docked pose is being recorded'
    assert refusal(facts(pose=DOCKED)) == ''  # overwrites the docked pose


def test_auto_record_takes_only_a_verified_tight_pose():
    """Never the docked pose again (cleared), a carried pose, or a loose estimate."""
    tight = (0.05, math.radians(2.0))
    assert unrecordable('dock', tight, CFG) == 'localized from the docked pose itself'
    assert unrecordable('carried_over', tight, CFG).startswith('localized from a pose carried')
    for source in ('pose_estimate', 'origin', 'dock_origin', 'tag:3', 'scan_match'):
        assert unrecordable(source, tight, CFG) == ''
    loose = unrecordable('origin', (0.16, math.radians(1.0)), CFG)
    assert loose == (
        'sigma 0.16 m, 1.0 deg: above dock.record_max_sigma_xy (0.10 m) '
        'or dock.record_max_sigma_yaw_deg (3.0 deg)')  # fmt: skip
    assert unrecordable('tag:3', (0.02, math.radians(3.5)), CFG).startswith('sigma 0.02 m, 3.5')
    s10 = DockConfig(record_max_sigma_xy=0.3, record_max_sigma_yaw_deg=6.0)
    assert unrecordable('origin', (0.16, math.radians(3.5)), s10) == ''
