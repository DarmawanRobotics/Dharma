"""rosdep --skip-keys lists only keys that a manifest declares and rosdep cannot install."""

from __future__ import annotations

from pathlib import Path
import re

import pytest

ROOT = Path(__file__).resolve().parents[2]
FILES = [
    'docker/Dockerfile',
    '.github/workflows/ci.yml',
    'tooling/ci-package.yml',
    'scripts/setup.sh',
]
VENDOR = {'livox_ros_driver2', 'fast_lio', 'legkilo'}  # source packages, not always checked out


def skip_keys(name: str) -> list[str]:
    text = (ROOT / name).read_text(encoding='utf-8')
    found = re.findall(r'--skip-keys\s+"?([\w\- ]+)"?', text)
    return [key for keys in found for key in keys.split()]


@pytest.mark.parametrize('name', FILES)
def test_skip_keys_are_vendor_packages_only(name):
    assert set(skip_keys(name)) <= VENDOR, name


@pytest.mark.parametrize('name', [*FILES[:3], 'scripts/provision.sh'])
def test_loguru_is_still_installed(name):
    """dharma_utils imports loguru as an optional undeclared import: it is installed by hand."""
    assert 'loguru' in (ROOT / name).read_text(encoding='utf-8'), name


def test_no_manifest_declares_loguru():
    """Without a declared key rosdep never looks for loguru, so it needs no skip."""
    manifests = sorted((ROOT / 'src' / 'dharma').glob('*/*/**/package.xml'))
    if not manifests:
        pytest.skip('no stack checkout under src/dharma')
    depend = re.compile(r'<\w*depend[^>]*>\s*python3-loguru\s*<')
    assert [m for m in manifests if depend.search(m.read_text(encoding='utf-8'))] == []
