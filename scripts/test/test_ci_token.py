"""CI: the DHARMA_TOKEN job stops a run without the secret before any job clones the stack."""

from __future__ import annotations

import os
from pathlib import Path
import re
import subprocess

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
HUB = '.github/workflows/ci.yml'
PACKAGE = 'tooling/ci-package.yml'  # copied into every stack repository
SECRET = '${{ secrets.DHARMA_TOKEN }}'
GUIDE = 'docs/guide/New-Product-from-Template.md'


def jobs(workflow: str) -> dict:
    return yaml.safe_load((ROOT / workflow).read_text(encoding='utf-8'))['jobs']


def check_step(workflow: str) -> dict:
    """The step of the token job that reads the secret."""
    steps = [s for s in jobs(workflow)['token']['steps'] if 'run' in s]
    assert len(steps) == 1
    assert steps[0]['env'] == {'DHARMA_TOKEN': SECRET}
    return steps[0]


def run_check(workflow: str, token: str, cwd: Path) -> subprocess.CompletedProcess:
    """Run the check the way the runner does (bash -e), in a checkout at cwd."""
    env = {'PATH': os.environ['PATH'], 'DHARMA_TOKEN': token}
    return subprocess.run(
        ['bash', '-e', '-c', check_step(workflow)['run']],
        cwd=str(cwd),
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        check=False,
    )


def anchors(page: str) -> set:
    """The heading anchors GitHub gives a Markdown page."""
    headings = re.findall(r'(?m)^#+ +(.+)$', (ROOT / page).read_text(encoding='utf-8'))
    return {re.sub(r'[^a-z0-9 -]', '', h.lower()).replace(' ', '-') for h in headings}


@pytest.mark.parametrize('workflow', [HUB, PACKAGE])
def test_every_job_that_reads_the_secret_waits_for_the_token_job(workflow):
    users = [name for name, job in jobs(workflow).items() if SECRET in yaml.safe_dump(job)]
    assert len(users) > 1, 'no job reads the secret: the token job has nothing to guard'
    for name in users:
        needs = jobs(workflow)[name].get('needs', [])
        if name != 'token':
            assert 'token' in ([needs] if isinstance(needs, str) else needs), name


@pytest.mark.parametrize('workflow', [HUB, PACKAGE])
def test_a_set_secret_passes(workflow, tmp_path):
    (tmp_path / 'deps.repos').write_text('repositories: {}\n')
    result = run_check(workflow, 'github_pat_x', tmp_path)
    assert result.returncode == 0, result.stdout
    assert '::error' not in result.stdout


@pytest.mark.parametrize('workflow', [HUB, PACKAGE])
def test_an_empty_secret_stops_with_the_reason_and_the_guide(workflow, tmp_path):
    (tmp_path / 'deps.repos').write_text('repositories: {}\n')
    result = run_check(workflow, '', tmp_path)
    assert result.returncode == 1, result.stdout
    assert result.stdout.startswith('::error title=DHARMA_TOKEN is not set::'), result.stdout
    assert 'github_pat' not in result.stdout  # never echo a token
    link = re.search(r'https://github\.com/DarmawanRobotics/Dharma/blob/main/(\S+?)#([a-z0-9-]+)',
                     result.stdout)  # fmt: skip
    assert link, result.stdout
    assert link.group(1) == GUIDE
    assert link.group(2) in anchors(GUIDE)


@pytest.mark.parametrize('source', ['README.md', 'scripts/init_project.py', HUB, PACKAGE])
def test_what_points_to_the_guide_section_finds_it(source):
    """The hub README, the README of a new product and both error messages."""
    text = (ROOT / source).read_text(encoding='utf-8')
    found = set(re.findall(r'New-Product-from-Template\.md#([a-z0-9-]+)', text))
    assert found, source
    assert found <= anchors(GUIDE)
    assert 'DHARMA_TOKEN' in text


def test_a_stack_repository_without_dependencies_needs_no_secret(tmp_path):
    """dharma_utils and dharma_interfaces have no deps.repos: their CI clones nothing."""
    result = run_check(PACKAGE, '', tmp_path)
    assert result.returncode == 0, result.stdout
    assert '::error' not in result.stdout


def test_the_guide_says_what_the_token_is_and_where_it_goes():
    text = ' '.join((ROOT / GUIDE).read_text(encoding='utf-8').split())
    for fact in (
        'fine-grained personal access token',
        'Resource owner',
        'Repository access',
        'Contents',
        'Read-only',
        'repository secret',
        '`DHARMA_TOKEN`',
        'Authentication failed',
    ):
        assert fact in text, fact


def test_the_guide_names_every_job_a_missing_secret_skips():
    text = (ROOT / GUIDE).read_text(encoding='utf-8')
    waiting = [name for name, job in jobs(HUB).items() if 'token' in str(job.get('needs', ''))]
    assert len(waiting) > 1
    for name in waiting:
        assert f'`{name}`' in text, name
