"""Dead-code check: every definition in the package has a caller outside the tests."""

from __future__ import annotations

import ast
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'dharma_localization'


def production_sources() -> list[Path]:
    """Return the files that may call package code: the package, the launch files and setup.py."""
    return [*PACKAGE.rglob('*.py'), *(ROOT / 'launch').glob('*.py'), ROOT / 'setup.py']


def definitions(source: Path):
    """Yield (line, name) of the top-level functions and classes and of the class methods."""
    tree = ast.parse(source.read_text())
    members = [m for c in tree.body if isinstance(c, ast.ClassDef) for m in c.body]
    for node in [*tree.body, *members]:
        if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and not node.name.startswith('__'):
            yield node.lineno, node.name


def test_every_definition_has_a_caller_outside_the_tests():
    text = '\n'.join(p.read_text() for p in production_sources() if p.exists())
    unused = [
        f'{source.relative_to(ROOT)}:{line} {name}'
        for source in PACKAGE.rglob('*.py')
        for line, name in definitions(source)
        if len(re.findall(rf'\b{name}\b', text)) < 2
    ]
    assert not unused, 'no caller outside the tests:\n' + '\n'.join(unused)
