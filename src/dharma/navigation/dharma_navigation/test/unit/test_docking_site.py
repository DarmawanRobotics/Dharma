"""The dock tag is the site's tag with the role dock (site/tags); else its charging point."""

from __future__ import annotations

from dharma_navigation.core.docking.point_inputs import SiteView
from dharma_navigation.core.docking.site import choose_mode, dock_frame
from dharma_utils.math import Pose2D


def test_the_one_dock_tag_of_the_site_is_the_dock_frame():
    tags = [('base_map', ''), ('dock_7', 'dock')]
    assert dock_frame('lobby', tags) == ('dock_7', '')


def test_no_site_tags_yet_is_refused():
    frame, why = dock_frame(None, [])
    assert frame == '' and 'site/tags' in why


def test_no_site_loaded_is_refused():
    frame, why = dock_frame('', [])
    assert frame == '' and 'no site' in why


def test_none_or_two_dock_tags_are_refused_with_the_site_name():
    frame, why = dock_frame('lobby', [('base_map', '')])
    assert frame == '' and 'lobby' in why and 'no tag with the role dock' in why
    frame, why = dock_frame('lobby', [('dock_7', 'dock'), ('dock_9', 'dock')])
    assert frame == '' and 'lobby' in why and 'dock_7' in why and 'dock_9' in why


POINT = SiteView('lobby', point=Pose2D(1.0, 2.0, 0.5))
NO_POINT = SiteView('lobby')
DOCK = [('base_map', ''), ('dock_7', 'dock')]


def test_auto_prefers_the_dock_tag_then_the_charging_point():
    assert choose_mode('auto', 'lobby', DOCK, POINT) == ('tag', 'dock_7', '')
    assert choose_mode('auto', 'lobby', [('base_map', '')], POINT) == ('charging_point', '', '')
    two = [('dock_7', 'dock'), ('dock_9', 'dock')]
    assert choose_mode('auto', 'lobby', two, POINT) == ('charging_point', '', '')


def test_auto_without_either_names_both():
    mode, frame, why = choose_mode('auto', 'lobby', [], NO_POINT)
    assert (mode, frame) == ('', '')
    assert why == (
        'site lobby declares no tag with the role dock; no charging point either'
        ' (mark_dock sets it)'
    )
    assert 'site/tags' in choose_mode('auto', None, [], None)[2]


def test_a_fixed_mode_uses_only_its_own_docking():
    assert choose_mode('tag', 'lobby', [], POINT)[0] == ''
    assert choose_mode('charging_point', 'lobby', DOCK, POINT) == ('charging_point', '', '')
    assert choose_mode('charging_point', 'lobby', DOCK, NO_POINT)[2] == (
        'site lobby has no charging point: mark_dock sets it'
    )
    assert choose_mode('charging_point', None, [], None)[2] == (
        'no site/status received yet: the charging point comes from the active site'
    )
    assert choose_mode('charging_point', '', [], SiteView(''))[2] == (
        'no site loaded: load a site first'
    )
