from __future__ import annotations

from pathlib import Path

from dharma_utils.testing import check_manifest, check_package

ROOT = Path(__file__).resolve().parents[1]


def test_package_conventions():
    problems = check_package(ROOT)
    assert not problems, '\n'.join(problems)


def test_manifest_declares_what_is_imported():
    problems = check_manifest(ROOT)
    assert not problems, '\n'.join(problems)


def _changelog_sections(text: str) -> list[tuple[str, set[str]]]:
    """Split the changelog into (version heading, bullet first lines) pairs."""
    sections: list[tuple[str, set[str]]] = []
    for line in text.splitlines():
        if line.startswith('## '):
            sections.append((line, set()))
        elif line.startswith('- ') and sections:
            sections[-1][1].add(line)
    return sections


def test_released_versions_repeat_no_unreleased_entry():
    text = (ROOT.parent / 'CHANGELOG.md').read_text()
    sections = _changelog_sections(text)
    unreleased = next(bullets for heading, bullets in sections if 'Unreleased' in heading)
    copies = [
        f'{heading}: {bullet}'
        for heading, bullets in sections
        if 'Unreleased' not in heading
        for bullet in sorted(bullets & unreleased)
    ]
    assert not copies, '\n'.join(copies)
