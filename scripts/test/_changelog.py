"""The newest entries of a CHANGELOG: [Unreleased], or the latest release when it is empty."""

from __future__ import annotations


def newest(text: str, sep: str = '\n## [') -> str:
    """Return the body of [Unreleased], or of the next section when [Unreleased] is empty."""
    sections = text.split('## [Unreleased]', 1)[1].split(sep)
    if sections[0].strip() or len(sections) < 2:
        return sections[0]
    return sections[1].split(']', 1)[1]
