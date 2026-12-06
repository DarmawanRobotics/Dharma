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
# A package repository's CI checks out only its deps.repos: dharma_odometry declares fast_lio.
PACKAGE_CI = {'fast_lio'}
# An install command, not a comment that names loguru (apt install, apt_install, pip install).
INSTALL = re.compile(r'(apt(-get)?[ _]install[^\n]*python3-loguru|pip3? install[^\n]*loguru)')


def skip_keys(name: str) -> list[str]:
    text = (ROOT / name).read_text(encoding='utf-8')
    found = re.findall(r'--skip-keys\s+"?([\w\- ]+)"?', text)
    return [key for keys in found for key in keys.split()]


@pytest.mark.parametrize('name', FILES)
def test_skip_keys_are_vendor_packages_only(name):
    assert set(skip_keys(name)) <= VENDOR, name


def test_package_ci_skips_only_what_a_package_declares():
    """No skip key in the per-package CI names a vendor package no manifest declares."""
    assert set(skip_keys('tooling/ci-package.yml')) <= PACKAGE_CI


@pytest.mark.parametrize('name', [*FILES[:3], 'scripts/provision.sh'])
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


# The docs that describe the per-package CI, and the text that names its skip keys.
PACKAGE_CI_DOCS = {
    'docs/diagrams/ci.drawio': r'rosdep install \(skips ([^)]*)\)',
    'docs/diagrams/svg/ci.svg': r'rosdep install \(skips ([^)]*)\)',
    'docs/manual/chapters/development.tex': r'rosdep install\}? \(skipping (.*?), which',
}


@pytest.mark.parametrize('name', sorted(PACKAGE_CI_DOCS))
def test_package_ci_docs_name_the_template_skip_keys(name):
    """The CI diagram and the manual name the vendor keys the template skips, and no other."""
    text = (ROOT / name).read_text(encoding='utf-8')
    found = re.search(PACKAGE_CI_DOCS[name], text, re.DOTALL)
    assert found, name
    named = {key for key in VENDOR if key in found.group(1).replace('\\_', '_')}
    assert named == set(skip_keys('tooling/ci-package.yml')), name
