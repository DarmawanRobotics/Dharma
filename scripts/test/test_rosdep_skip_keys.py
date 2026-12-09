"""rosdep --skip-keys lists only keys that a manifest declares and rosdep cannot install."""

from __future__ import annotations

from pathlib import Path
import re

import pytest

ROOT = Path(__file__).resolve().parents[2]
FILES = [
    'docker/Dockerfile',
    '.github/workflows/ci.yml',
    'scripts/setup.sh',
]
VENDOR = {'livox_ros_driver2', 'fast_lio'}  # source packages, not always checked out
# An install command, not a comment that names loguru (apt install, apt_install, pip install).
INSTALL = re.compile(r'(apt(-get)?[ _]install[^\n]*python3-loguru|pip3? install[^\n]*loguru)')


def skip_keys(name: str) -> list[str]:
    text = (ROOT / name).read_text(encoding='utf-8')
    found = re.findall(r'--skip-keys\s+"?([\w\- ]+)"?', text)
    return [key for keys in found for key in keys.split()]


@pytest.mark.parametrize('name', FILES)
def test_skip_keys_are_vendor_packages_only(name):
    assert set(skip_keys(name)) <= VENDOR, name


def test_setup_skips_the_vendor_keys_whatever_is_checked_out():
    """FAST_LIO alone (setup.sh install fast_lio) still declares livox_ros_driver2."""
    text = (ROOT / 'scripts' / 'setup.sh').read_text(encoding='utf-8')
    keys = re.search(r'^EXTERNAL_KEYS="([^"]*)"$', text, re.MULTILINE)
    assert keys and set(keys.group(1).split()) == VENDOR
    calls = re.findall(r'rosdep (?:check|install) [^\n]*', text.replace('\\\n', ' '))
    assert len(calls) == 2, calls
    assert all('--skip-keys "$EXTERNAL_KEYS"' in call for call in calls), calls


@pytest.mark.parametrize('name', [*FILES[:2], 'scripts/provision.sh'])
def test_loguru_is_still_installed(name):
    """dharma_utils imports loguru as an optional undeclared import: it is installed by hand."""
    text = (ROOT / name).read_text(encoding='utf-8')
    assert INSTALL.search(text), name


def test_no_manifest_declares_loguru():
    """Without a declared key rosdep never looks for loguru, so it needs no skip."""
    manifests = sorted((ROOT / 'src' / 'dharma').glob('*/*/**/package.xml'))
    if not manifests:
        pytest.skip('no stack checkout under src/dharma')
    depend = re.compile(r'<\w*depend[^>]*>\s*python3-loguru\s*<')
    assert [m for m in manifests if depend.search(m.read_text(encoding='utf-8'))] == []
