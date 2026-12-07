"""scripts/test/_changelog.py: the newest entries survive the next [Unreleased] entry."""

from __future__ import annotations

from _changelog import newest

RELEASED = '## [0.3.0] - 2026-12-07\n\n- released entry\n\n## [0.2.0] - 2026-12-01\n\n- old\n'


def test_an_empty_unreleased_section_gives_the_latest_release():
    text = f'# Changelog\n\n## [Unreleased]\n\n{RELEASED}'
    assert 'released entry' in newest(text)
    assert 'old' not in newest(text)


def test_an_unreleased_entry_keeps_the_latest_release():
    # The checks of the last release's entries must not fail when the next change is recorded.
    text = f'# Changelog\n\n## [Unreleased]\n\n- next entry\n\n{RELEASED}'
    assert 'next entry' in newest(text)
    assert 'released entry' in newest(text)
    assert 'old' not in newest(text)
