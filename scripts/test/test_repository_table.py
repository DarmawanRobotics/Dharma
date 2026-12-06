"""The repository table exists once, in the guide, and lists every repository."""

from __future__ import annotations

from pathlib import Path
import re

import yaml

ROOT = Path(__file__).resolve().parents[2]
GUIDE = ROOT / 'docs' / 'guide' / 'README.md'
ROW = re.compile(r'^\| \[(\w+)\]\(https://github\.com/DarmawanRobotics/\1\)', re.MULTILINE)
SKIP = {'src', 'node_modules', 'build', 'install', 'log', '.git'}


def markdown_files() -> list[Path]:
    return [p for p in ROOT.rglob('*.md') if not SKIP & set(p.relative_to(ROOT).parts)]


def test_only_the_guide_has_a_repository_table():
    tables = [p for p in markdown_files() if ROW.search(p.read_text(encoding='utf-8'))]
    assert tables == [GUIDE]


def test_the_guide_lists_every_repository():
    repos = yaml.safe_load((ROOT / 'dharma.repos').read_text(encoding='utf-8'))['repositories']
    names = {path.split('/')[-1] for path in repos} | {'Dharma'}
    assert set(ROW.findall(GUIDE.read_text(encoding='utf-8'))) == names


def test_readme_links_to_the_table():
    assert 'docs/guide/README.md#repositories' in (ROOT / 'README.md').read_text(encoding='utf-8')
