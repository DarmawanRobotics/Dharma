"""The version in the manifests is the newest release of the changelog."""

from __future__ import annotations

from pathlib import Path
import re

from dharma_bridge import __version__

ROOT = Path(__file__).resolve().parents[2]


def test_manifests_agree():
    package = re.search(r'<version>(.+?)</version>', (ROOT / 'package.xml').read_text())
    setup = re.search(r"version='(.+?)'", (ROOT / 'setup.py').read_text())
    assert package.group(1) == setup.group(1) == __version__


def test_changelog_has_the_release():
    releases = re.findall(
        r'^## \[(\d[^\]]*)\] - \d{4}-\d{2}-\d{2}$', (ROOT / 'CHANGELOG.md').read_text(), re.M
    )
    assert releases and releases[0] == __version__
