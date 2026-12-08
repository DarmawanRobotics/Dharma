"""On the charging pile: resting, the start table, the fix and the records (no ROS)."""

from __future__ import annotations

import math
import os

import pytest

from dharma_localization.core.config import DockConfig
from dharma_localization.core.dock import (
    WORDS,
    DockView,
    Facts,
    Pile,
    Start,
    Step,
    charge_word,
    not_docked,
    plan_fix,
    plan_start,
    record_refusal,
    should_record,
    site_of,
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


def test_charge_state_words_are_the_driver_contracts():
    assert [charge_word(w) for w in WORDS] == list(WORDS)
    assert charge_word(' Charging\n') == 'charging'
    assert charge_word('IDLE') == 'idle'
    assert charge_word('full') is None and charge_word('') is None


def test_a_window_settles_once_after_settle_sec():
    pile = Pile()
    steps = run(pile, (0.0, 0.5, 0.99))
    assert not any(s.settled for s in steps) and pile.left(0.5, CFG) == pytest.approx(0.5)
    (edge,) = run(pile, (1.0,))
    assert edge.settled and edge.first and pile.settled and pile.left(1.0, CFG) == 0.0
    assert run(pile, (1.5, 9.0)) == [Step(), Step()]  # one edge per window


@pytest.mark.parametrize('word', ['idle', 'docking', 'undocking', 'error', None])
def test_another_word_or_none_is_not_the_pile(word):
    pile = Pile()
    assert not any(s.settled for s in run(pile, (0.0, 2.0, 4.0), facts(word=word)))
    assert pile.episode is None and pile.left(4.0, CFG) == CFG.settle_sec


def test_charging_without_its_publisher_is_not_the_pile():
    pile = Pile()
    assert not any(s.settled for s in run(pile, (0.0, 2.0), facts(alive=False)))
    assert facts(alive=False).off_pile() == 'charge_state is unknown'
    assert facts(word=None, heard=False).off_pile() == 'charge_state is unknown'
    assert facts(word='idle').off_pile() == 'charge_state is idle'


def test_a_word_or_publisher_change_ends_the_stay():
    pile = Pile()
    run(pile, (0.0, 0.5))
    assert pile.step(0.6, facts(word='idle'), HERE, CFG).ended == ''  # had not settled
    run(pile, (1.0, 2.0))  # a new stay from 1.0, settled at 2.0
    assert pile.step(2.5, facts(alive=False), HERE, CFG).ended == 'charge_state is unknown'
    assert pile.episode is None


def test_moving_restarts_the_window_and_a_nudge_settles_a_second_one():
    pile = Pile()
    run(pile, (0.0,))
    pile.step(0.8, facts(), Pose2D(1.05, 2.0, 0.5), CFG)  # moved 5 cm: the window restarts
    assert not pile.step(1.2, facts(), Pose2D(1.05, 2.0, 0.5), CFG).settled
    assert pile.step(1.8, facts(), Pose2D(1.06, 2.0, 0.5), CFG).first  # 1 cm: still
    turned = Pose2D(1.06, 2.0, 0.5 + math.radians(2.0))
    assert not pile.step(2.0, facts(), turned, CFG).settled and not pile.settled
    second = pile.step(3.0, facts(), turned, CFG)
    assert second.settled and not second.first


def test_stale_odometry_ends_the_stay():
    pile = Pile()
    run(pile, (0.0, 1.0))
    stale = 'odometry stale: nothing valid on /s10/odom for 0.6 s'
    assert pile.step(1.5, facts(odometry=stale), None, CFG).ended == stale
    assert pile.episode is None
    assert run(pile, (2.0, 3.0))[-1].first  # a new stay once it is fresh again


def test_reset_restart_site_and_pose_changes_rearm_a_cleared_pose_does_not():
    pile = Pile()
    run(pile, (0.0, 1.0), facts(pose=DOCKED))
    assert pile.end('localization reset') == 'localization reset'
    assert run(pile, (1.1, 2.1), facts(pose=DOCKED))[-1].first
    cleared = pile.step(2.5, facts(pose=None), HERE, CFG)
    assert cleared.ended == '' and pile.episode.pose == DOCKED  # a cleared pose keeps the stay
    assert pile.step(2.6, facts(pose=DOCKED), HERE, CFG).ended == ''  # the same pose again
    moved = Pose2D(3.1, -1.0, 1.2)
    assert pile.step(2.7, facts(pose=moved), HERE, CFG).ended == 'docked pose changed'
    run(pile, (2.8, 3.8), facts(pose=moved))
    assert pile.step(4.0, facts(site='hall', tags='lab'), HERE, CFG).ended == 'site changed'
    pile.step(4.1, facts(), HERE, CFG)
    assert pile.step(4.2, facts(pose=DOCKED), HERE, CFG).ended == ''  # had not settled
    assert pile.end('odometry restarted') == ''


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
    for late in (facts(word=None, heard=False, pose=DOCKED), facts(alive=False, pose=DOCKED),
                 facts(pose=DOCKED)):  # fmt: skip
        assert start(late, elapsed=15.0) == away  # no word, no publisher, never still
    assert start(facts(word='docking')) == (Start.ODOM_ORIGIN, '')
    assert start(facts(site='', tags=''), elapsed=15.0) == (Start.ODOM_ORIGIN, '')
    assert 'lab has a docked pose' in not_docked('lab')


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
    assert refusal(facts(), source='dock') == ''  # the site has no docked pose (cleared)
    assert refusal(facts(pose=DOCKED), busy=True) == 'a docked pose is being recorded'
    assert refusal(facts(pose=DOCKED)) == ''  # overwrites the docked pose


def test_the_site_of_a_tags_file_is_its_first_folder_under_sites_dir(tmp_path, monkeypatch):
    sites = tmp_path / 'sites'
    (sites / 'lab').mkdir(parents=True)
    assert site_of(str(sites / 'lab' / 'tags.json'), str(sites)) == 'lab'
    assert site_of(str(sites / 'lab' / 'old' / 'tags.json'), str(sites)) == 'lab'
    assert site_of(str(sites / 'tags.json'), str(sites)) == ''
    assert site_of(str(tmp_path / 'other' / 'tags.json'), str(sites)) == ''
    assert site_of(str(sites) + '-x/lab/tags.json', str(sites)) == ''
    assert site_of('', str(sites)) == '' and site_of(str(sites / 'lab'), '') == ''
    os.symlink(sites, tmp_path / 'link')
    assert site_of(str(tmp_path / 'link' / 'lab' / 'tags.json'), str(sites)) == 'lab'
    monkeypatch.setenv('HOME', str(tmp_path))
    assert site_of(str(sites / 'lab' / 'tags.json'), '~/sites') == 'lab'
