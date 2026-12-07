"""docs/manual/tools/reference.py: packages found by package.xml, the --check comparison."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location(
    'reference', ROOT / 'docs' / 'manual' / 'tools' / 'reference.py'
)
ref = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = ref
SPEC.loader.exec_module(ref)

MANIFEST = '<?xml version="1.0"?>\n<package format="3">\n  <name>{}</name>\n</package>\n'


def package(root: Path, folder: str, name: str) -> Path:
    (root / folder).mkdir(parents=True, exist_ok=True)
    (root / folder / 'package.xml').write_text(MANIFEST.format(name))
    return root / folder


def test_packages_are_found_at_any_depth(tmp_path):
    flat = package(tmp_path, 'dharma/navigation/dharma_navigation', 'dharma_navigation')
    nested = package(
        tmp_path, 'dharma/navigation/dharma_navigation/dharma_control', 'dharma_control'
    )
    assert ref.find_packages(tmp_path) == {'dharma_navigation': flat, 'dharma_control': nested}


def test_the_name_comes_from_the_manifest_not_the_folder(tmp_path):
    folder = package(tmp_path, 'core/utils', 'dharma_utils')
    assert ref.find_packages(tmp_path) == {'dharma_utils': folder}


def test_build_install_and_hidden_folders_are_skipped(tmp_path):
    src = package(tmp_path, 'src/dharma_utils', 'dharma_utils')
    for folder in ('build/dharma_utils', 'install/x/dharma_utils', '.wt/a/dharma_utils'):
        package(tmp_path, folder, 'dharma_utils')
    assert ref.find_packages(tmp_path) == {'dharma_utils': src}


def test_a_package_twice_fails(tmp_path):
    package(tmp_path, 'a/dharma_utils', 'dharma_utils')
    package(tmp_path, 'b/dharma_utils', 'dharma_utils')
    with pytest.raises(ValueError, match='dharma_utils twice'):
        ref.find_packages(tmp_path)


def test_a_missing_package_is_named(tmp_path):
    package(tmp_path, 'dharma_utils', 'dharma_utils')
    with pytest.raises(SystemExit, match='dharma_sim'):
        ref.package_roots(tmp_path, ['dharma_utils', 'dharma_sim'])


def test_every_package_of_the_tables_is_in_the_hub():
    names = set(ref.find_packages(ROOT / 'src'))
    assert set(ref.PACKAGES) | {'dharma_interfaces'} <= names


def test_differences(tmp_path):
    fresh, committed = tmp_path / 'fresh', tmp_path / 'committed'
    fresh.mkdir()
    committed.mkdir()
    (fresh / 'same.tex').write_text('a\n')
    (committed / 'same.tex').write_text('a\n')
    assert ref.differences(fresh, committed) == []
    (fresh / 'params_new.tex').write_text('new\n')
    (committed / 'params_old.tex').write_text('old\n')
    diff = ''.join(ref.differences(fresh, committed))
    assert '+new' in diff
    assert '-old' in diff
