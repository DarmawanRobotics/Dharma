"""The docs name the dock as the site's tag with the role dock, not the tag.frame parameter."""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
GUIDE = ROOT / 'docs' / 'guide'


def flat(text: str) -> str:
    """Return text with every run of whitespace as one space."""
    return ' '.join(text.split())


def guide_section(name: str, heading: str) -> str:
    """Return one '## heading' section of a guide with whitespace flattened."""
    text = (GUIDE / name).read_text(encoding='utf-8')
    return flat(text.split(f'\n## {heading}\n', 1)[1].split('\n## ', 1)[0])


def test_the_navigation_guide_takes_the_dock_from_the_site_tags():
    docking = guide_section('Navigation.md', 'Docking and charging')
    assert '`tag.frame`' not in docking
    assert '`"role": "dock"`' in docking
    assert '`docking/dock` is refused' in docking
    assert 'not exactly one' in docking


def test_the_sites_guide_gives_existing_sites_the_dock_role():
    tags = guide_section('Mapping-and-Sites.md', 'Record the tags')
    assert '`"role": "dock"`' in tags
    assert 'existing site' in tags


def test_the_manual_names_no_default_dock_frame():
    text = flat((ROOT / 'docs' / 'manual' / 'chapters' / 'perception.tex').read_text())
    assert '\\frm{charging_dock} by default' not in text
    assert '\\code{role} \\code{dock}' in text


def test_the_changelog_records_the_dock_role_docs():
    text = (ROOT / 'CHANGELOG.md').read_text(encoding='utf-8')
    unreleased = flat(text.split('## [Unreleased]', 1)[1].split('\n## [', 1)[0])
    assert 'dharma_navigation #22' in unreleased


def test_the_manual_docking_table_has_no_tag_frame():
    # dharma_navigation #22 removed tag.frame; navigation.tex inputs this generated table.
    text = (ROOT / 'docs' / 'manual' / 'generated' / 'params_docking.tex').read_text()
    assert '\\code{tag.frame}' not in text
    assert '\\code{tag.normal_axis}' in text
