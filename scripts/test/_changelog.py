"""The newest entries of a CHANGELOG: [Unreleased] and the latest release."""

from __future__ import annotations


def newest(text: str, sep: str = '\n## [') -> str:
    """Return the body of [Unreleased] followed by the body of the latest release."""
    # A check of the last release's entries keeps passing once the next change is recorded.
    sections = text.split('## [Unreleased]', 1)[1].split(sep)
    if len(sections) < 2:
        return sections[0]
    return sections[0] + sections[1].split(']', 1)[1]
