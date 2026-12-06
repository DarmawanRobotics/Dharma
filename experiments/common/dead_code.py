"""Find the public dharma_utils names (__all__ of its subpackages) that nothing else uses."""

from __future__ import annotations

import ast
from pathlib import Path

from common import stack

TEST_DIRS = frozenset(('test', 'tests'))
ALLOWED = {
    # The A9 tag declarations: their readers (localization, sim, mapping, docking, perception)
    # come in the pull requests that follow dharma_utils #17.
    'io.SiteTag': 'A9, readers follow',
    'io.read_site_tags': 'A9, readers follow',
    'io.TAG_FAMILIES': 'A9, readers follow',
    'io.TAG_KEYS': 'A9, readers follow',
    'io.TAG_ROLES': 'A9, readers follow',
    'io.TAG_ROLE_DOCK': 'A9, readers follow',
    'io.SITES_DIR': 'T7, the packages take their default from it next',
    'io.NAME_RE': 'the site name rule, for tools that name a site',
    'io.format_route': 'the inverse of parse_route, for tools that write a route',
    # The robot profile's sections and choices: reached as RobotProfile attributes, named for
    # type hints and for tools that list the choices.
    'robot.MEASURED': 'S1, the fields a node that moves the robot needs measured',
    'robot.CMD_VEL_TYPES': 'choices of robot.driver.cmd_vel_type',
    'robot.KINEMATICS': 'choices of robot.kinematics',
    'robot.ODOMETRY_MODES': 'choices of robot.odometry.mode',
    'robot.Driver': 'section of RobotProfile',
    'robot.Frames': 'section of RobotProfile',
    'robot.OdometrySource': 'section of RobotProfile',
    'ros.TfResult': 'return type of the TF lookups',
    'config.resolve_annotation': 'the type resolution of the parameter binder, for plugins',
    # The shared sweep (dharma_utils #19): the pieces of the one separation model.
    'safety.box_distance': 'shared sweep, part of the separation model',
    'safety.entry_distances': 'shared sweep, part of the separation model',
    'safety.rounded_entry_distances': 'shared sweep, part of the separation model',
    'safety.translation_clearance': 'until T5',
    'math.Hold': 'a latch of the math toolbox',
    'math.LegacyGenerator': 'the Foxy random generator, returned by make_rng',
    'math.flatten': 'math toolbox',
    'math.tilt_of': 'named for removal in T9, still exported',
    # Test helpers: their callers are tests, which this check does not count.
    'testing.Collector': 'test helper',
    'testing.Spinner': 'test helper',
    'testing.check_manifest': 'test helper',
    'testing.check_package': 'test helper',
    'testing.wait_for': 'test helper',
}


def utils_package() -> Path:
    """Return the dharma_utils package directory the experiments import."""
    for root in stack.roots():
        package = root / 'dharma_utils' / 'dharma_utils'
        if package.is_dir():
            return package
    raise ImportError(f'dharma_utils not found under {[str(r) for r in stack.roots()]}')


def scan_roots(utils: Path) -> list[Path]:
    """Return the directories whose code counts as a caller: the stack, the hub's own code."""
    hub = stack.HUB
    found = [hub / 'src' / 'dharma', hub / 'src' / 'robot_bringup', hub / 'experiments']
    found += [hub / 'scripts', utils.parent]
    return [r for r in found if r.is_dir()]


def is_all(node: ast.AST) -> bool:
    """Return True for an assignment to __all__."""
    targets = getattr(node, 'targets', [])
    return isinstance(node, ast.Assign) and any(getattr(t, 'id', '') == '__all__' for t in targets)


def public_names(utils: Path) -> dict[str, str]:
    """Return each name in a subpackage's __all__ with its subpackage-qualified label."""
    names = {}
    for init in sorted(utils.glob('*/__init__.py')):
        for node in ast.parse(init.read_text()).body:
            if is_all(node):
                for name in ast.literal_eval(node.value):
                    names[name] = f'{init.parent.name}.{name}'
    return names


def defined(tree: ast.Module) -> set[str]:
    """Return the names a module defines at its top level."""
    out = set()
    for node in tree.body:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            out.add(node.name)
        elif isinstance(node, ast.Assign):
            out |= {t.id for t in node.targets if isinstance(t, ast.Name)}
        elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
            out.add(node.target.id)
    return out


def used(tree: ast.Module) -> set[str]:
    """Return the names and attributes a module reads; imports and __all__ do not count."""
    skip = {id(n) for node in tree.body if is_all(node) for n in ast.walk(node)}
    out = set()
    for node in ast.walk(tree):
        if id(node) in skip:
            continue
        if isinstance(node, ast.Name):
            out.add(node.id)
        elif isinstance(node, ast.Attribute):
            out.add(node.attr)
    return out


def sources(roots: list[Path]) -> set[Path]:
    """Return the Python files under roots, without test directories."""
    files = set()
    for root in roots:
        for file in root.rglob('*.py'):
            if not TEST_DIRS & set(file.relative_to(root).parts):
                files.add(file.resolve())
    return files


def unused_names(utils: Path, roots: list[Path]) -> list[str]:
    """Return the labels of the public names no module outside the defining one reads."""
    names = public_names(utils)
    callers = set()
    for file in sorted(sources(roots)):
        try:
            tree = ast.parse(file.read_text())
        except OSError:  # removed while the tree is scanned (a checkout being edited)
            continue
        callers |= (used(tree) - defined(tree)) & set(names)
    return sorted(label for name, label in names.items() if name not in callers)
