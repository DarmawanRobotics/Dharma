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
