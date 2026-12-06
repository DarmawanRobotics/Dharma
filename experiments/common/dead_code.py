"""Find the public dharma_utils names (__all__ of its subpackages) that nothing else uses."""

from __future__ import annotations

import ast
from pathlib import Path

from common import stack

TEST_DIRS = frozenset(('test', 'tests'))
# Names kept on purpose: each has a reader the check cannot see or a tracked pull request that
# brings one. An entry that gains a caller or leaves __all__ fails test_dead_code.py.
ALLOWED = {
    # The A9 tag declarations: their readers (localization, sim, mapping, docking, perception)
    # come in the pull requests that follow dharma_utils #17.
    'io.TAG_FAMILIES': 'A9, readers follow',
    'io.TAG_ROLES': 'A9, readers follow',
    # T5: dharma_navigation and dharma_control still hold copies; they switch to these.
    'safety.swept_clearance': 'T5, navigation and control switch to it',
    'safety.ALLOWANCE_M': 'T5, navigation and control switch to it',
    'safety.protective_distance': 'T5, navigation and control switch to it',
    'safety.separation_speed': 'T5, navigation and control switch to it',
    'safety.translation_clearance': 'T5, navigation and control switch to it',
    # The robot profile's sections and choices: nodes reach them as RobotProfile attributes.
    'robot.CMD_VEL_TYPES': 'choices of robot.driver.cmd_vel_type',
    'robot.KINEMATICS': 'choices of robot.kinematics',
    'robot.ODOMETRY_MODES': 'choices of robot.odometry.mode',
    # The fields to measure: require_measured reads it inside robot; the template's test reads it
    # (tests are skipped here) since the hub's own bringup.py went to dharma_bringup.
    'robot.MEASURED': 'fields to measure, read by the template test',
    'robot.Driver': 'section of RobotProfile',
    'robot.Frames': 'section of RobotProfile',
    'robot.OdometrySource': 'section of RobotProfile',
    'math.LegacyGenerator': 'what default_rng returns on numpy < 1.17 (Foxy)',
    # Test helpers: their callers are the tests of every package, which this check skips.
    'testing.Collector': 'test helper',
    'testing.Spinner': 'test helper',
    'testing.check_manifest': 'test helper',
    'testing.check_package': 'test helper',
    'testing.wait_for': 'test helper',
}
# Dead names that still wait for their removal from dharma_utils (T9). Not a reason to keep a
# name: the list only shrinks, and an entry has to go when its name leaves __all__.
REMOVE = {
    'log.get_logger': 'T9, no caller (node.get_logger() is rclpy)',
    'math.finite': 'T9, no caller',
    'math.Hold': 'T9, no caller',
    'math.flatten': 'T9, no caller',
    'math.tilt_of': 'T9, no caller',
    'io.NAME_RE': 'T9, no caller outside io (valid_name is the public rule)',
    'io.format_route': 'T9, no caller',
    'io.read_tags': 'A9, no caller since localization reads read_site_tags',
    'config.resolve_annotation': 'T9, used only inside config',
    'ros.TfResult': 'T9, used only inside ros.tf',
    'safety.box_distance': 'T9, used only inside safety.sweep',
    'safety.entry_distances': 'T9, used only inside safety.sweep',
    'safety.rounded_entry_distances': 'T9, used only inside safety.sweep',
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


def chain_root(node: ast.AST) -> str:
    """Return the name at the root of an attribute chain such as a.b.c, or ''."""
    while isinstance(node, ast.Attribute):
        node = node.value
    return node.id if isinstance(node, ast.Name) else ''


def inside(file: Path, root: Path) -> bool:
    """Return True when file is root or below it (Path.is_relative_to needs Python 3.9)."""
    return file == root or root in file.parents


def module_parts(file: Path) -> tuple:
    """Return the path of the module a file holds, without suffix and without __init__."""
    parts = file.with_suffix('').parts
    return parts[:-1] if parts[-1] == '__init__' else parts


def imported(file: Path, node: ast.ImportFrom) -> tuple:
    """Return the module parts an import names: dotted for an absolute one, a path if relative."""
    if not node.level:
        return tuple((node.module or '').split('.'))
    base = file.parent
    for _ in range(node.level - 1):
        base = base.parent
    return base.joinpath(*(node.module or '').split('.')).parts


def bound(node: ast.ImportFrom, names) -> dict[str, str]:
    """Return the local names an import binds to names: {alias or name: name}."""
    return {a.asname or a.name: a.name for a in node.names if a.name in names}


class Module:
    """One scanned file: what it binds by import from dharma_utils and which of it it reads."""

    def __init__(self, file: Path, utils: Path, names: set[str]):
        self.file = file
        self.parts = module_parts(file)
        self.tree = ast.parse(file.read_text(encoding='utf-8'))
        nodes = list(ast.walk(self.tree))
        self.imports = [(imported(file, n), n) for n in nodes if isinstance(n, ast.ImportFrom)]
        self.names = {}  # local name -> public name, bound by an import from dharma_utils
        self.modules = set()  # local names bound to a dharma_utils module
        for node in nodes:
            if isinstance(node, ast.Import):
                aliases = [a for a in node.names if a.name.split('.')[0] == 'dharma_utils']
                self.modules |= {a.asname or 'dharma_utils' for a in aliases}
        for module, node in self.imports:
            relative = node.level and inside(Path(*module), utils)
            if relative or (not node.level and module[0] == 'dharma_utils'):
                self.names.update(bound(node, names))
                self.modules |= {a.asname or a.name for a in node.names if a.name not in names}

    def exports(self, module: tuple) -> bool:
        """Return True when an import of module (dotted or a relative path) reads this file."""
        if Path(*module).is_absolute():
            return self.parts == module
        return self.parts[-len(module) :] == module

    def bind_re_exports(self, exporters: list[Module]):
        """Bind what this file imports from a file that imported it from dharma_utils."""
        for module, node in self.imports:
            for exporter in exporters:
                if exporter is not self and exporter.exports(module):
                    self.names.update(bound(node, set(exporter.names.values())))

    def used(self) -> set[str]:
        """Return the public names this file reads; imports and __all__ do not count."""
        skip = {id(n) for node in self.tree.body if is_all(node) for n in ast.walk(node)}
        out = set()
        for node in ast.walk(self.tree):
            if id(node) in skip:
                continue
            if isinstance(node, ast.Name) and isinstance(node.ctx, ast.Load):
                if node.id in self.names:
                    out.add(self.names[node.id])
            elif isinstance(node, ast.Attribute) and chain_root(node.value) in self.modules:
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
    """Return the labels of the public names no file reads through an import of dharma_utils."""
    names = public_names(utils)
    utils = utils.resolve()
    modules = []
    for file in sorted(sources(roots)):
        try:
            modules.append(Module(file, utils, set(names)))
        except OSError:  # removed while the tree is scanned (a checkout being edited)
            continue
    exporters = [m for m in modules if m.names and not inside(m.file, utils)]
    callers = set()
    for module in modules:
        module.bind_re_exports(exporters)
        callers |= module.used()
    return sorted(label for name, label in names.items() if name not in callers)


def stale_allowed(allowed: dict, unused: list[str], public: set[str]) -> list[str]:
    """Return the allowed labels that are no public name any more or that have a caller now."""
    called = public - set(unused)
    gone = [f'{label}: not a public name' for label in allowed if label not in public]
    used = [f'{label}: has a caller' for label in allowed if label in called]
    return sorted(gone + used)
