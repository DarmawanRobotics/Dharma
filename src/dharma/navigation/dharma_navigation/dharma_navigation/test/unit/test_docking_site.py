"""The dock tag is the site's tag with the role dock (site/tags)."""

from __future__ import annotations

from dharma_navigation.core.docking.site import dock_frame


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
