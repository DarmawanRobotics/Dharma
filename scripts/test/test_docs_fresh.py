"""scripts/docs_fresh.py: no committed docs export may be older than its sources."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location('docs_fresh', ROOT / 'scripts' / 'docs_fresh.py')
fresh = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = fresh
SPEC.loader.exec_module(fresh)

SOURCES = [
    'docs/diagrams/repos.drawio',
    'docs/manual/dharma_manual.tex',
    'docs/manual/tools/reference.py',
    'docs/paper/dharma.tex',
    'docs/paper/references.bib',
    'docs/authors.tex',
    'docs/macros.tex',
]
EXPORTS = [
    'docs/diagrams/pdf/repos.pdf',
    'docs/diagrams/svg/repos.svg',
    'docs/pdf/dharma_manual.pdf',
    'docs/pdf/dharma_paper.pdf',
]


def git(cwd: Path, *args: str) -> str:
    identity = ['-c', 'user.name=test', '-c', 'user.email=test@example.com']
    return subprocess.run(
        ['git', *identity, *args], cwd=cwd, capture_output=True, text=True, check=True
    ).stdout.strip()


def change(repo: Path, *paths: str, message: str = 'change') -> None:
    for path in paths:
        file = repo / path
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text(file.read_text() + 'x' if file.exists() else 'x')
    git(repo, 'add', '-A')
    git(repo, 'commit', '-q', '-m', message)


@pytest.fixture
def repo(tmp_path):
    """A repository with every source and every export committed together."""
    git(tmp_path, 'init', '-q')
    git(tmp_path, 'symbolic-ref', 'HEAD', 'refs/heads/main')  # Focal git: no init -b
    change(tmp_path, *SOURCES, *EXPORTS, message='docs')
    return tmp_path


def stale(repo: Path) -> list:
    return sorted(line.split(':')[0] for line in fresh.stale(repo))


def test_fresh_when_exported_in_the_same_commit(repo):
    assert stale(repo) == []


def test_a_diagram_changed_without_its_exports(repo):
    change(repo, 'docs/diagrams/repos.drawio')
    assert stale(repo) == ['docs/diagrams/pdf/repos.pdf', 'docs/diagrams/svg/repos.svg']


def test_an_export_in_a_later_commit_is_fresh(repo):
    change(repo, 'docs/diagrams/repos.drawio')
    change(repo, 'docs/diagrams/pdf/repos.pdf', 'docs/diagrams/svg/repos.svg')
    assert 'docs/diagrams/svg/repos.svg' not in stale(repo)
    assert 'docs/diagrams/pdf/repos.pdf' not in stale(repo)


def test_a_new_diagram_needs_both_exports(repo):
    change(repo, 'docs/diagrams/new.drawio', 'docs/diagrams/svg/new.svg')
    assert stale(repo) == ['docs/diagrams/pdf/new.pdf']


def test_a_diagram_export_makes_both_documents_stale(repo):
    change(repo, 'docs/diagrams/pdf/repos.pdf')
    assert stale(repo) == ['docs/pdf/dharma_manual.pdf', 'docs/pdf/dharma_paper.pdf']


def test_a_chapter_makes_only_the_manual_stale(repo):
    change(repo, 'docs/manual/chapters/new.tex')
    assert stale(repo) == ['docs/pdf/dharma_manual.pdf']


def test_the_generator_is_no_source_of_the_manual(repo):
    change(repo, 'docs/manual/tools/reference.py')
    assert stale(repo) == []


def test_the_bibliography_makes_both_documents_stale(repo):
    change(repo, 'docs/paper/references.bib')
    assert stale(repo) == ['docs/pdf/dharma_manual.pdf', 'docs/pdf/dharma_paper.pdf']


def test_an_export_rebuilt_on_another_branch_does_not_count(repo):
    """The export must contain the source change, not only be newer."""
    git(repo, 'switch', '-q', '-c', 'side')
    change(repo, 'docs/diagrams/pdf/repos.pdf', 'docs/diagrams/svg/repos.svg')
    git(repo, 'switch', '-q', 'main')
    change(repo, 'docs/diagrams/repos.drawio')
    git(repo, 'merge', '-q', '--no-edit', 'side')
    assert 'docs/diagrams/svg/repos.svg' in stale(repo)


def test_main_fails_and_names_the_rebuild(repo, capsys, monkeypatch):
    change(repo, 'docs/authors.tex')
    monkeypatch.setattr(sys, 'argv', ['docs_fresh.py', '--repo', str(repo)])
    assert fresh.main() == 1
    out = capsys.readouterr().out
    assert 'docs/pdf/dharma_paper.pdf: older than its sources' in out
    assert 'make -C docs pdf' in out


def test_main_refuses_a_shallow_clone(repo, tmp_path, monkeypatch):
    change(repo, 'docs/authors.tex', 'docs/pdf/dharma_manual.pdf', 'docs/pdf/dharma_paper.pdf')
    shallow = tmp_path / 'shallow'
    git(tmp_path, 'clone', '-q', '--depth', '1', repo.as_uri(), str(shallow))
    monkeypatch.setattr(sys, 'argv', ['docs_fresh.py', '--repo', str(shallow)])
    assert fresh.main() == 2


def test_the_hub_exports_are_fresh():
    """The committed docs of this repository (CI checks out the whole history)."""
    shallow = subprocess.run(
        ['git', 'rev-parse', '--is-shallow-repository'],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    if shallow.returncode != 0 or shallow.stdout.strip() == 'true':
        pytest.skip('no git history here (shallow clone, or a worktree seen from a container)')
    assert fresh.stale(ROOT) == []


def test_ci_checks_and_builds_the_docs():
    import yaml

    jobs = yaml.safe_load((ROOT / '.github/workflows/ci.yml').read_text(encoding='utf-8'))['jobs']
    check = jobs['docs-check']['steps']
    assert check[0]['with']['fetch-depth'] == 0  # docs_fresh.py needs the history
    runs = '\n'.join(step.get('run', '') for step in check)
    assert 'reference.py --check' in runs
    assert 'scripts/docs_fresh.py' in runs
    pdf = '\n'.join(step.get('run', '') for step in jobs['docs-pdf']['steps'])
    assert 'make -C docs manual paper' in pdf
    assert 'undefined references' in pdf
    upload = [s for s in jobs['docs-pdf']['steps'] if 'upload-artifact' in s.get('uses', '')]
    assert upload and upload[0]['with']['if-no-files-found'] == 'error'
