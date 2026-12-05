"""Imports of a package compared with the dependencies its package.xml declares."""

from __future__ import annotations

import ast
from pathlib import Path
import sys
import sysconfig
from xml.etree import ElementTree

# Python module -> rosdep key, each one resolved on Ubuntu 20.04, 22.04 and 24.04. A module that
# is not listed is a ROS package, declared under its own name (or as python3-<module>).
ROSDEP_KEYS = {
    'cv2': 'python3-opencv',
    'numpy': 'python3-numpy',
    'pytest': 'python3-pytest',
    'ruamel': 'python3-ruamel.yaml',
    'scipy': 'python3-scipy',
    'yaml': 'python3-yaml',
}
TEST_RUNNER = 'python3-pytest'  # needed by a package with tests, whether a test imports it or not
RUNTIME_TAGS = ('depend', 'exec_depend')
TEST_TAGS = ('depend', 'exec_depend', 'test_depend')
EXCEPTION = 'undeclared_import'  # tag under <export>: a module without rosdep key, and why
UNGUARDED = f'an {EXCEPTION} must be guarded by except ImportError'
IMPORT_ERRORS = {'ImportError', 'ModuleNotFoundError'}
SKIPPED = ('build', 'install', 'log')


def check_manifest(root: Path) -> list[str]:
    """Return the imports package.xml does not declare and the known keys nothing imports."""
    root = Path(root)
    if not (root / 'package.xml').is_file():
        return [f'{root}: no package.xml']
    package = ElementTree.parse(root / 'package.xml').getroot()
    runtime, test = _keys(package, RUNTIME_TAGS), _keys(package, TEST_TAGS)
    reasons = {e.get('module', '?'): e.text for e in package.findall(f'export/{EXCEPTION}')}
    problems, imported = [], set()
    for rel, module, line, optional in _dependencies(root, package.findtext('name', '').strip()):
        top = module.split('.')[0]
        imported.add(top)
        key = ROSDEP_KEYS.get(top, top)
        accepted = {key, f'python3-{top}'}
        if optional or accepted & (test if rel.parts[0] == 'test' else runtime):
            continue
        if top in reasons:  # rosdep cannot install it: the package has to work without it
            problems.append(f'{rel}:{line} imports {module}: {UNGUARDED}')
            continue
        note = ' (test_depend only)' if accepted & test else ''
        problems.append(f'{rel}:{line} imports {module}: package.xml does not declare {key}{note}')
    declared = {(e.text or '').strip() for e in package if e.tag.endswith('depend')}
    problems += _unused(declared, imported, has_tests=(root / 'test').is_dir())
    return problems + _exception_problems(reasons, imported)


def _dependencies(root: Path, name: str):
    """Yield (file, module, line, optional) for every import that is not local or standard."""
    own = {name} | {p.parent.name for p in root.glob('*/__init__.py')}
    helpers = {p.stem for p in (root / 'test').rglob('*.py')}
    stdlib = stdlib_modules()
    for path in sorted(root.rglob('*.py')):
        rel = path.relative_to(root)
        if rel.parts[0] in SKIPPED or 'resource' in rel.parts or rel.parts == ('setup.py',):
            continue
        local = own | helpers if rel.parts[0] == 'test' else own
        for module, line, optional in _imports(ast.parse(path.read_text(encoding='utf-8'))):
            top = module.split('.')[0]
            if not (top in stdlib or top in local or _is_sibling(top, path.parent)):
                yield rel, module, line, optional


def stdlib_modules() -> frozenset:
    """Return the top-level module names of the standard library."""
    names = getattr(sys, 'stdlib_module_names', None)  # Python 3.10+
    if names is None:
        names = _stdlib_on_disk()
    return frozenset(names) | frozenset(sys.builtin_module_names)


def _stdlib_on_disk() -> set:
    """Return what the standard library directories hold (Python 3.8 and 3.9 keep no list)."""
    names = set()
    for directory in {sysconfig.get_paths()[key] for key in ('stdlib', 'platstdlib')}:
        for entry in Path(directory).iterdir():
            if entry.suffix == '.py' or (entry / '__init__.py').is_file():
                names.add(entry.stem)
        names.update(p.name.split('.')[0] for p in Path(directory, 'lib-dynload').glob('*.so'))
    return names


def _keys(package: ElementTree.Element, tags: tuple) -> set:
    return {(e.text or '').strip() for tag in tags for e in package.findall(tag)}


def _is_sibling(top: str, directory: Path) -> bool:
    """Return True for a module next to a script or launch file (not inside a package)."""
    if (directory / '__init__.py').is_file():
        return False
    return (directory / f'{top}.py').is_file() or (directory / top / '__init__.py').is_file()


def _imports(node: ast.AST, optional: bool = False):
    """Yield (module, line, optional); optional is an import with a fallback when it fails."""
    if isinstance(node, ast.Import):
        for alias in node.names:
            yield alias.name, node.lineno, optional
    elif isinstance(node, ast.ImportFrom):
        if node.level == 0 and node.module:
            yield node.module, node.lineno, optional
    elif isinstance(node, ast.Try):
        guarded = optional or _has_fallback(node)
        for child in node.body:
            yield from _imports(child, guarded)
        for child in (*node.handlers, *node.orelse, *node.finalbody):
            yield from _imports(child, optional)
    else:
        for child in ast.iter_child_nodes(node):
            yield from _imports(child, optional)


def _has_fallback(node: ast.Try) -> bool:
    """Return True when 'except ImportError' goes on without the module (it does not raise)."""
    for handler in node.handlers:
        if _catches_import_error(handler):
            return not isinstance(handler.body[-1], ast.Raise)
    return False


def _catches_import_error(handler: ast.ExceptHandler) -> bool:
    caught = handler.type.elts if isinstance(handler.type, ast.Tuple) else [handler.type]
    return any(isinstance(c, ast.Name) and c.id in IMPORT_ERRORS for c in caught)


def _unused(declared: set, imported: set, has_tests: bool) -> list[str]:
    problems = []
    for module, key in sorted(ROSDEP_KEYS.items(), key=lambda item: item[1]):
        runs_tests = key == TEST_RUNNER and has_tests
        if key in declared and module not in imported and not runs_tests:
            problems.append(f'package.xml declares {key}: nothing imports {module}')
    return problems


def _exception_problems(reasons: dict, imported: set) -> list[str]:
    problems = []
    for module, reason in sorted(reasons.items()):
        if not (reason or '').strip():
            problems.append(
                f'package.xml: {EXCEPTION} of {module} gives no reason (how is it installed?)'
            )
        elif module not in imported:
            problems.append(f'package.xml: {EXCEPTION} of {module}, which nothing imports')
    return problems
