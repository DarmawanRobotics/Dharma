"""Package conventions checked by every package's test_style.py."""

from __future__ import annotations

import ast
from pathlib import Path

from dharma_utils.testing.py38 import py38_problems

MAX_LINES = 300
MAX_TEST_LINES = 400
ROS_MODULES = ('rclpy', 'tf2_ros', 'tf2_py', 'launch', 'launch_ros', 'message_filters')
ROS_SUFFIXES = ('.msg', '.srv', '.action')

# Set by rclpy.node.Node.__init__ (Humble and Jazzy), not visible through dir(Node).
NODE_INTERNALS = {
    '_allow_undeclared_parameters', '_clients', '_clock', '_context', '_default_callback_group',
    '_descriptors', '_guards', '_logger', '_logger_service', '_on_set_parameters_callbacks',
    '_parameter_event_publisher', '_parameter_overrides', '_parameter_service', '_parameters',
    '_post_set_parameters_callbacks', '_pre_set_parameters_callbacks', '_publishers',
    '_rate_group', '_services', '_subscriptions', '_time_source', '_timers',
    '_type_description_service',
}  # fmt: skip
NODE_PUBLIC = {
    'clients', 'context', 'default_callback_group', 'executor', 'guards', 'handle', 'publishers',
    'services', 'subscriptions', 'timers', 'waitables',
}  # fmt: skip
NODE_BASES = {'Node', 'DharmaNode'}


def check_package(root: Path, foxy: bool | None = None) -> list[str]:
    """Return every convention problem under root (Foxy checks when ruff targets py38)."""
    root = Path(root)
    if foxy is None:
        foxy = targets_py38(root)
    problems = []
    for path in sorted(root.rglob('*.py')):
        rel = path.relative_to(root)
        if rel.parts[0] in ('build', 'install', 'log') or 'resource' in rel.parts:
            continue
        problems += _check_file(path, rel, foxy)
    return problems


def targets_py38(root: Path) -> bool:
    """Return True when the nearest ruff.toml above root targets Python 3.8."""
    for directory in (root, *root.resolve().parents):
        config = directory / 'ruff.toml'
        if config.is_file():
            return 'target-version = "py38"' in config.read_text(encoding='utf-8')
    return False


def _check_file(path: Path, rel: Path, foxy: bool) -> list[str]:
    text = path.read_text(encoding='utf-8')
    is_test = rel.parts[0] == 'test'
    limit = MAX_TEST_LINES if is_test else MAX_LINES
    problems = []
    lines = text.count('\n') + 1
    if lines > limit:
        problems.append(f'{rel}: {lines} lines (max {limit}), split it')
    tree = ast.parse(text, filename=str(path))
    if 'core' in rel.parts[:-1] and not is_test:
        problems += [f'{rel}:{line} core/ imports {name}' for name, line in _ros_imports(tree)]
    problems += _shadowed_members(tree, rel)
    problems += _long_docstrings(tree, rel)
    if foxy:
        problems += py38_problems(text, tree, rel)
    return problems


def _long_docstrings(tree: ast.AST, rel: Path) -> list[str]:
    """Return the docstrings spanning more than one line (the convention is one line)."""
    kinds = (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)
    problems = []
    for node in ast.walk(tree):
        doc = ast.get_docstring(node, clean=False) if isinstance(node, kinds) else None
        if doc and '\n' in doc.strip():
            line = node.body[0].lineno
            problems.append(f'{rel}:{line} docstring of more than one line, shorten it')
    return problems


def _ros_imports(tree: ast.AST):
    for node in ast.walk(tree):
        names = []
        if isinstance(node, ast.Import):
            names = [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom) and node.module:
            names = [node.module]
        for name in names:
            if name.split('.')[0] in ROS_MODULES or name.endswith(ROS_SUFFIXES):
                yield name, node.lineno
            if name.startswith(('dharma_utils.ros', 'dharma_utils.testing')):
                yield name, node.lineno


def _node_members() -> set:
    names = NODE_PUBLIC | NODE_INTERNALS
    try:
        from rclpy.node import Node
    except ImportError:
        return names
    return names | {n for n in dir(Node) if not n.startswith('__')}


# Deliberate extensions of rclpy's Node by the base class (guarded publishers, subscriptions
# without QoS event handlers).
BASE_OVERRIDES = {'DharmaNode': frozenset({'create_publisher', 'create_subscription'})}


def _shadowed_members(tree: ast.AST, rel: Path) -> list[str]:
    forbidden = _node_members() - {'destroy_node'}
    problems = []
    for cls in (n for n in ast.walk(tree) if isinstance(n, ast.ClassDef)):
        bases = {
            b.attr if isinstance(b, ast.Attribute) else getattr(b, 'id', '') for b in cls.bases
        }
        if not bases & NODE_BASES:
            continue
        for name, line in _defined_names(cls):
            if name in forbidden and name not in BASE_OVERRIDES.get(cls.name, ()):
                problems.append(f'{rel}:{line} {cls.name}.{name} shadows rclpy Node')
    return problems


def _defined_names(cls: ast.ClassDef):
    for item in cls.body:
        if isinstance(item, (ast.FunctionDef, ast.AsyncFunctionDef)):
            yield item.name, item.lineno
    for node in ast.walk(cls):
        targets = node.targets if isinstance(node, ast.Assign) else []
        if isinstance(node, (ast.AnnAssign, ast.AugAssign)):
            targets = [node.target]
        for target in targets:
            for t in ast.walk(target):
                if isinstance(t, ast.Attribute) and getattr(t.value, 'id', '') == 'self':
                    yield t.attr, node.lineno
