"""
Python 3.8 (ROS 2 Foxy) problems that ruff cannot see.

Runtime features of Python 3.9+ and ROS APIs that differ between distros (use
dharma_utils.config, dharma_utils.ros.compat and dharma_utils.ros.launch instead).

A line ending in ``# foxy: ok`` is skipped (the compat layer itself).
"""

from __future__ import annotations

import ast

OLD_NUMPY = '(numpy 1.14 in the Foxy env)'
GENERICS = {'tuple', 'list', 'dict', 'set', 'frozenset', 'type'}
NEW_FUNCTIONS = {
    ('itertools', 'pairwise'): 'zip(xs, xs[1:])',
    ('functools', 'cache'): 'functools.lru_cache(maxsize=None)',
    ('math', 'lcm'): 'a plain helper',
    ('asyncio', 'to_thread'): 'loop.run_in_executor',
    ('typing', 'get_type_hints'): 'dharma_utils.config.type_hints',
    ('rclpy.signals', 'SignalHandlerOptions'): 'dharma_utils.ros.compat.init',
    ('rclpy.exceptions', 'ParameterUninitializedException'): 'dharma_utils.ros.compat',
    ('rclpy', 'try_shutdown'): 'dharma_utils.ros.compat.try_shutdown (Foxy cannot init after it)',
    ('importlib.resources', 'files'): 'ament_index_python / os.path',
    ('ast', 'unparse'): 'source segments (ast.get_source_segment)',
    ('types', 'NoneType'): 'type(None)',
    ('argparse', 'BooleanOptionalAction'): "action='store_true'",
    ('math', 'nextafter'): 'an explicit tolerance',
    ('np.random', 'default_rng'): f'dharma_utils.math.default_rng {OLD_NUMPY}',
    ('numpy.random', 'default_rng'): f'dharma_utils.math.default_rng {OLD_NUMPY}',
    ('np.random', 'SeedSequence'): f'dharma_utils.math.default_rngs {OLD_NUMPY}',
    ('numpy.random', 'SeedSequence'): f'dharma_utils.math.default_rngs {OLD_NUMPY}',
    ('rclpy.wait_for_message', 'wait_for_message'): 'a subscription and wait_for',
    ('launch.actions', 'ResetLaunchConfigurations'): 'explicit launch arguments',
    ('launch.actions', 'AppendEnvironmentVariable'): 'SetEnvironmentVariable',
    ('launch_ros.actions', 'SetUseSimTime'): "SetParameter('use_sim_time', ...)",
    ('launch_ros.parameter_descriptions', 'ParameterFile'): 'a plain path (OpaqueFunction)',
    ('launch_ros.parameter_descriptions', 'ParameterValue'): 'an OpaqueFunction',
}
NO_FOXY_MODULES = {
    'tf2_geometry_msgs': 'dharma_utils.ros.convert / dharma_utils.math',
    'zoneinfo': 'datetime.timezone',
    'graphlib': 'a plain topological sort',
}
NEW_METHODS = {
    'removeprefix': 's[len(prefix):] if s.startswith(prefix) else s',
    'removesuffix': 's[: -len(suffix)] if suffix and s.endswith(suffix) else s',
    'bit_count': "bin(n).count('1')",
    'is_relative_to': 'dharma_utils.io.resolve_inside or a try/relative_to',
    'with_stem': 'path.with_name(stem + path.suffix)',
    'sleep_for': 'time.sleep or a timer',
    'get_fully_qualified_name': 'node.get_namespace() and node.get_name()',
}
NEW_ATTRIBUTES = {
    'resolve_topic_name': 'dharma_utils.ros.compat.resolve_topic_name(node, name) (Galactic+)',
}
NEW_KEYWORDS = {
    ('zip', 'strict'): 'zip() after an explicit length check',
    ('dataclass', 'slots'): 'a plain dataclass',
    ('dataclass', 'kw_only'): 'a plain dataclass',
    ('entry_points', 'group'): 'dharma_utils.plugins.entry_points(group)',
    ('Node', 'ros_arguments'): 'dharma_utils.ros.launch.node',
    ('Node', 'respawn'): 'dharma_utils.ros.launch.node',
    ('GroupAction', 'forwarding'): 'dharma_utils.ros.launch.group',
    ('init', 'signal_handler_options'): 'dharma_utils.ros.compat.init',
    ('ParameterDescriptor', 'dynamic_typing'): 'dharma_utils.ros.compat.parameter_descriptor',
}


PRAGMA = '# foxy: ok'


def py38_problems(text: str, tree: ast.AST, rel) -> list[str]:
    """Return 'file:line message' for every construct that breaks on Python 3.8 / Foxy."""
    allowed = {n for n, line in enumerate(text.splitlines(), 1) if line.rstrip().endswith(PRAGMA)}
    annotations = _annotation_nodes(tree)
    problems = []
    for node in ast.walk(tree):
        message = _problem(node, annotations)
        if message and node.lineno not in allowed:
            problems.append(f'{rel}:{node.lineno} {message} (Python 3.8 / Foxy)')
    return problems


def _annotation_nodes(tree: ast.AST) -> set:
    """Return the ids of every node inside an annotation (never evaluated at runtime)."""
    roots = []
    for node in ast.walk(tree):
        if isinstance(node, (ast.AnnAssign, ast.arg)) and node.annotation is not None:
            roots.append(node.annotation)
        elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.returns:
            roots.append(node.returns)
    return {id(n) for root in roots for n in ast.walk(root)}


def _problem(node: ast.AST, annotations: set) -> str | None:
    if id(node) in annotations:
        return None
    if isinstance(node, ast.Subscript) and _name(node.value) in GENERICS:
        return f'{_name(node.value)}[...] at runtime: use typing.{_name(node.value).title()}'
    if isinstance(node, (ast.Import, ast.ImportFrom)):
        return _import_problem(node)
    if isinstance(node, ast.Attribute):
        return _attribute_problem(node)
    if isinstance(node, ast.Call):
        return _call_problem(node)
    return None


def _attribute_problem(node: ast.Attribute) -> str | None:
    hint = NEW_FUNCTIONS.get((_name(node.value), node.attr))
    if hint:
        return f'{_name(node.value)}.{node.attr}: use {hint}'
    if node.attr in NEW_ATTRIBUTES and not _is_compat(node.value):
        return f'.{node.attr}: use {NEW_ATTRIBUTES[node.attr]}'
    return None


def _import_problem(node) -> str | None:
    modules = [a.name for a in node.names] if isinstance(node, ast.Import) else [node.module]
    for module in filter(None, modules):
        hint = NO_FOXY_MODULES.get(module.split('.')[0])
        if hint:
            return f'{module} is not on Foxy: use {hint}'
    if isinstance(node, ast.ImportFrom) and node.module:
        for alias in node.names:
            hint = NEW_FUNCTIONS.get((node.module, alias.name))
            if hint:
                return f'{node.module}.{alias.name}: use {hint}'
    return None


def _call_problem(node: ast.Call) -> str | None:
    func = node.func
    name = func.attr if isinstance(func, ast.Attribute) else _name(func)
    if isinstance(func, ast.Attribute) and name in NEW_METHODS:
        return f'.{name}(): use {NEW_METHODS[name]}'
    for keyword in node.keywords:
        hint = NEW_KEYWORDS.get((name, keyword.arg))
        if hint:
            return f'{name}({keyword.arg}=): use {hint}'
    if name == 'isinstance' and len(node.args) == 2 and isinstance(node.args[1], ast.BinOp):
        return 'isinstance(x, A | B): use isinstance(x, (A, B))'
    return None


def _is_compat(node: ast.AST) -> bool:
    """Return True for the receiver of a call into the compat module (compat.<helper>)."""
    return _name(node).split('.')[-1] == 'compat'


def _name(node: ast.AST) -> str:
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, ast.Attribute):
        return f'{_name(node.value)}.{node.attr}'
    return ''
