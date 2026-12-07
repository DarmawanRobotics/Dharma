"""The repository table exists once, in the guide, and lists every repository."""

from __future__ import annotations

from pathlib import Path
import re

from tracked import repo_files

ROOT = Path(__file__).resolve().parents[2]
GUIDE = ROOT / 'docs' / 'guide' / 'README.md'
ROW = re.compile(r'^\| \[(\w+)\]\(https://github\.com/DarmawanRobotics/\1\)', re.MULTILINE)
TEX_ROW = re.compile(r'^\s*\\pkg\{dharma_\w+\} &', re.MULTILINE)
SKIP = {'src'}  # the packages' READMEs; worktrees and build output are not tracked


def markdown_files(root: Path = ROOT) -> list[Path]:
    return [
        p
        for p in repo_files(root)
        if p.suffix == '.md' and not SKIP & set(p.relative_to(root).parts)
    ]


def test_only_the_guide_has_a_repository_table():
    tables = [p for p in markdown_files() if ROW.search(p.read_text(encoding='utf-8'))]
    assert tables == [GUIDE]


def test_the_manual_has_no_repository_table():
    """The manual and the paper point to the guide instead of a second, stale copy."""
    docs = ROOT / 'docs'
    tex = [p for p in repo_files(ROOT) if p.suffix == '.tex' and docs in p.parents]
    assert tex, 'no LaTeX sources found'
    assert [p for p in tex if TEX_ROW.search(p.read_text(encoding='utf-8'))] == []


def test_the_guide_lists_the_hub_only():
    """The stack repositories were merged into the hub; dharma_robots holds the robot files."""
    assert set(ROW.findall(GUIDE.read_text(encoding='utf-8'))) <= {'Dharma', 'dharma_robots'}


def test_readme_links_to_the_table():
    assert 'docs/guide/README.md#repositories' in (ROOT / 'README.md').read_text(encoding='utf-8')


def test_a_worktree_or_build_output_does_not_change_the_files(tmp_path):
    """Worktrees under .wt/ and build-*/install-* folders are not the repository's files."""
    import subprocess

    def git(*args):
        subprocess.run(['git', '-C', str(tmp_path), *args], check=True, capture_output=True)

    (tmp_path / 'docs').mkdir()
    (tmp_path / 'docs' / 'a.md').write_text('a\n')
    git('init', '-q')
    git('add', '.')
    before = markdown_files(tmp_path)
    for folder in ('.wt/sys/docs', '.wt/sys/install-jazzy/x', 'build-foxy/x', 'log/x'):
        (tmp_path / folder).mkdir(parents=True)
        (tmp_path / folder / 'b.md').write_text(
            '| [Dharma](https://github.com/DarmawanRobotics/Dharma)\n'
        )
    assert markdown_files(tmp_path) == before == [tmp_path / 'docs' / 'a.md']
