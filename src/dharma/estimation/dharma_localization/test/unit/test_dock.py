"""On the charging pile: the words, resting there and the site of a tags file (no ROS)."""

from __future__ import annotations

import math
import os
from types import SimpleNamespace

import pytest

from dharma_localization.core.config import DockConfig
from dharma_localization.core.dock import (
    WORDS,
    DockView,
    Facts,
    Pile,
    Step,
    charge_word,
    site_frame,
    site_of,
    view_of,
)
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
    assert charge_word('line_charging') == 'line_charging'  # a cable: a word, not the pile
    assert facts(word='line_charging').off_pile() == 'charge_state is line_charging'


def test_a_window_settles_once_after_settle_sec():
    pile = Pile()
    steps = run(pile, (0.0, 0.5, 0.99))
    assert not any(s.settled for s in steps) and pile.left(0.5, CFG) == pytest.approx(0.5)
    (edge,) = run(pile, (1.0,))
    assert edge.settled and edge.first and pile.settled and pile.left(1.0, CFG) == 0.0
    assert run(pile, (1.5, 9.0)) == [Step(), Step()]  # one edge per window


@pytest.mark.parametrize('word', ['idle', 'docking', 'line_charging', 'undocking', 'error', None])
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


STALE = 'odometry stale: nothing valid on /s10/odom for 0.2 s'


def test_odometry_stale_longer_than_the_pause_ends_the_stay():
    pile = Pile()
    run(pile, (0.0, 1.0))
    assert pile.step(1.5, facts(odometry=STALE), None, CFG) == Step()  # a pause
    assert pile.step(2.5, facts(odometry=STALE), None, CFG) == Step()  # 1.0 s: still one
    assert pile.step(2.55, facts(odometry=STALE), None, CFG).ended == STALE
    assert pile.episode is None and pile.moved == STALE
    assert run(pile, (3.0, 4.0))[-1].first  # a new stay once it is fresh again


def test_a_short_stall_pauses_the_window_without_counting():
    pile = Pile()
    run(pile, (0.0, 0.4))
    ep = pile.episode
    assert pile.step(0.5, facts(odometry=STALE), None, CFG) == Step()
    assert pile.step(1.2, facts(odometry=STALE), None, CFG) == Step()
    assert pile.step(1.3, facts(), None, CFG) == Step()  # no odometry yet: still the pause
    assert run(pile, (1.35, 1.8)) == [Step(), Step()]  # 0.85 s of pause do not count
    (edge,) = run(pile, (1.86,))
    assert edge.settled and edge.first and pile.episode is ep
    pile.step(2.0, facts(odometry=STALE), None, CFG)
    moved = Pose2D(1.1, 2.0, 0.5)  # back 10 cm away: a new window of the same stay
    assert pile.step(2.3, facts(), moved, CFG) == Step() and not pile.settled
    assert pile.episode is ep and pile.moved == 'the robot moved on the pile'
    second = run(pile, (3.3,), pose=moved)[0]
    assert second.settled and not second.first


def test_an_explicit_pose_holds_until_charge_state_leaves_charging():
    pile = Pile()
    run(pile, (0.0, 1.0))
    pile.overridden = True
    for t in (1.1, 2.0, 2.2):  # a stall longer than the pause ends the stay, not the hold
        pile.step(t, facts(odometry=STALE), None, CFG)
    assert pile.episode is None and pile.overridden
    run(pile, (3.0, 4.0))
    assert pile.overridden
    pile.step(4.1, facts(alive=False), HERE, CFG)  # nobody behind charging: off the pile
    assert not pile.overridden
    pile.overridden = True
    pile.step(4.2, facts(word='idle'), HERE, CFG)
    assert not pile.overridden
    run(pile, (5.0, 6.0))
    pile.overridden = True
    pile.end('localization reset')
    assert not pile.overridden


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


def status(**fields) -> SimpleNamespace:
    """A SiteStatus of lab without a docked pose, a map, routes, tags or a charging point."""
    values = {'site': 'lab', 'has_dock_pose': False, 'dock_x': 0.0, 'dock_y': 0.0,
              'dock_yaw': 0.0, 'has_map': False, 'mapping': False, 'routes': 0, 'tags': 0,
              'has_charging_point': False}  # fmt: skip
    values.update(fields)
    return SimpleNamespace(**values)


def test_what_holds_the_frame_of_a_site():
    assert site_frame(False, 0, 0, False) == ''  # a new site: the pile may become its origin
    assert site_frame(True, 1, 0, False) == 'a map, 1 route'
    assert site_frame(False, 2, 4, True) == '2 routes, 4 surveyed tags, a charging point'
    assert view_of(status()) == DockView('lab', None, '')
    assert view_of(status(mapping=True, routes=1)).frame == 'a map, 1 route'  # being mapped
    docked = view_of(status(has_dock_pose=True, dock_x=1.0, dock_y=2.0, dock_yaw=0.5))
    assert docked.pose == Pose2D(1.0, 2.0, 0.5) and docked.frame == ''
    assert view_of(status(has_dock_pose=True, dock_x=math.nan)).pose is None
