"""CI: the stack is in this repository, so no job clones it or needs a token for it."""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
WORKFLOW = (ROOT / '.github/workflows/ci.yml').read_text(encoding='utf-8')


def test_no_job_reads_a_token_for_the_stack():
    assert 'DHARMA_TOKEN' not in WORKFLOW


def test_no_job_clones_the_stack():
    assert 'dharma.repos' not in WORKFLOW
    assert not (ROOT / 'dharma.repos').exists()


def test_build_test_tests_every_package_of_the_workspace():
    """The stack packages too: before, each stack repository ran its own tests."""
    assert "grep -v '^dharma_'" not in WORKFLOW
