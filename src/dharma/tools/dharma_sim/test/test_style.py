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


def test_tests_take_the_robot_from_its_file():
    """S1: no test builds a RobotProfile from the defaults (placeholders for body and brakes)."""
    tests = [
        f for f in ROOT.glob('test/**/*.py') if f.name not in ('conftest.py', 'test_style.py')
    ]
    assert [str(f.relative_to(ROOT)) for f in tests if 'RobotProfile(' in f.read_text()] == []
