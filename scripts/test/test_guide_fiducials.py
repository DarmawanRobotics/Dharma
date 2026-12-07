"""The docs name the ArUco detector as the bringup default and the switch as breaking."""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
GUIDE = ROOT / 'docs' / 'guide'


def flat(text: str) -> str:
    """Return text with every run of whitespace as one space."""
    return ' '.join(text.split())


def unreleased() -> str:
    """Return the [Unreleased] part of the hub CHANGELOG."""
    text = (ROOT / 'CHANGELOG.md').read_text(encoding='utf-8')
    return text.split('## [Unreleased]', 1)[1].split('\n## [', 1)[0]


def migration_section() -> str:
    """Return the section of the product guide for products made before dharma_bringup."""
    text = (GUIDE / 'New-Product-from-Template.md').read_text(encoding='utf-8')
    return text.split('Products made before dharma_bringup', 1)[1].split('\n## ', 1)[0]


def test_the_changelog_marks_the_aruco_default_as_breaking():
    entries = flat(unreleased()).split(' - ')
    breaking = [e for e in entries if e.startswith('**Breaking:**')]
    assert any('`fiducials_detector`' in e and '`aruco`' in e for e in breaking)


def test_the_migration_guide_marks_the_aruco_default_as_breaking():
    steps = flat(migration_section())
    assert '**Breaking:** the tag detector is now' in steps
    assert '`fiducials_detector: apriltag`' in steps
    assert '`tags.json`' in steps


def test_the_localization_and_navigation_guides_name_aruco_as_the_default():
    for name in ('Localization.md', 'Navigation.md'):
        text = flat((GUIDE / name).read_text(encoding='utf-8'))
        assert 'aruco_detector_node' in text, name
        assert '`fiducials_detector:=apriltag`' in text, name


def chapter(name: str) -> str:
    """Return one chapter of the LaTeX manual with whitespace flattened."""
    return flat((ROOT / 'docs' / 'manual' / 'chapters' / name).read_text(encoding='utf-8'))


def test_the_manual_names_aruco_as_the_default_and_apriltag_as_the_option():
    for name in ('localization.tex', 'navigation.tex', 'perception.tex'):
        text = chapter(name)
        assert 'aruco_detector_node' in text, name
        assert '\\code{fiducials_detector:=apriltag}' in text, name
    assert 'apriltag_ros} today' not in chapter('localization.tex')
    assert 'drop-in for' not in chapter('perception.tex')


def test_the_manual_describes_the_aruco_markers_from_the_site_tags():
    text = chapter('perception.tex')
    assert '\\topic{site/tags}' in text
    for removed in ('\\param{ids}', '\\param{dictionary}', '\\param{sizes}'):
        assert removed not in text, removed


def test_the_manual_lists_aruco_first_as_the_default_detector():
    assert '(\\code{aruco}, the default, or \\code{apriltag})' in chapter('development.tex')
    interfaces = chapter('interfaces.tex')
    assert '& ArUco detector (\\code{apriltag_ros} with \\code{fiducials_detector:=apriltag})' in (
        interfaces
    )
