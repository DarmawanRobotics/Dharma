"""On the charging pile: the words, resting there and the site of a tags file (no ROS)."""

from __future__ import annotations

import math
import os

import pytest

from dharma_localization.core.config import DockConfig
from dharma_localization.core.dock import WORDS, DockView, Facts, Pile, Step, charge_word, site_of
from dharma_utils.math import Pose2D

CFG = DockConfig(enabled=True, settle_sec=1.0)
HERE = Pose2D(1.0, 2.0, 0.5)  # odom->base on the pile
DOCKED = Pose2D(3.0, -1.0, 1.2)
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
