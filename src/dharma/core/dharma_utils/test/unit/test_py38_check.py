from __future__ import annotations

import ast
import textwrap

from dharma_utils.testing import check_package
from dharma_utils.testing.py38 import py38_problems

SAMPLE = textwrap.dedent(
    """
    from __future__ import annotations
    from itertools import pairwise
    import functools
    from dataclasses import dataclass

    Alias = tuple[int, ...]


    def f(a: list[int], b: dict[str, int] | None = None) -> tuple[int, ...]:
        x: list[int] = []
        isinstance(a, int | float)
        zip(a, a, strict=True)
        'abc'.removeprefix('a')
        functools.cache(f)
        flags = 1 | 2
        return tuple(x), flags


    @dataclass(slots=True)
    class C:
        names: tuple[str, ...] = ()


    rclpy.try_shutdown()
    Node(package='p', executable='e', ros_arguments=[], respawn=True)
    rclpy.try_shutdown()  # foxy: ok
    compat.try_shutdown()
    import tf2_geometry_msgs
    from launch_ros.parameter_descriptions import ParameterFile
    Path('a').is_relative_to('b')
    """
)


def _lines(problems):
    return sorted(int(p.split(':')[1].split()[0]) for p in problems)


def test_runtime_py39_features_are_reported():
    problems = py38_problems(SAMPLE, ast.parse(SAMPLE), 'x.py')
    assert _lines(problems) == [3, 7, 12, 13, 14, 15, 20, 25, 26, 29, 30, 31], '\n'.join(problems)
    text = '\n'.join(problems)
    hints = (
        'zip(xs, xs[1:])', 'typing.Tuple', 'isinstance(x, (A, B))', 'length check',
        'removeprefix', 'lru_cache', 'a plain dataclass', 'compat.try_shutdown',
        'ros.launch.node', 'not on Foxy', 'OpaqueFunction', 'resolve_inside',
    )  # fmt: skip
    for hint in hints:
        assert hint in text, hint
    assert all(p.endswith('(Python 3.8 / Foxy)') for p in problems)


def test_annotations_and_compat_calls_are_fine():
    clean = textwrap.dedent(
        """
        from __future__ import annotations
        from typing import Tuple

        Alias = Tuple[int, ...]


        def f(a: list[int] | None, *rest: tuple[str, ...], **kw: dict[str, int]) -> set[int]:
            names: frozenset[str] = frozenset()
            return {len(names)}
        """
    )
    assert py38_problems(clean, ast.parse(clean), 'y.py') == []


def test_foxy_checks_follow_the_ruff_target(tmp_path):
    (tmp_path / 'pkg').mkdir()
    (tmp_path / 'pkg' / 'mod.py').write_text('"""Doc."""\n\nX = list[int]\n')
    (tmp_path / 'ruff.toml').write_text('target-version = "py310"\n')
    assert not check_package(tmp_path / 'pkg')
    (tmp_path / 'ruff.toml').write_text('target-version = "py38"\n')
    assert check_package(tmp_path / 'pkg')
    assert not check_package(tmp_path / 'pkg', foxy=False)


def test_numpy_and_rclpy_newer_apis_are_reported():
    text = textwrap.dedent(
        """
        import numpy as np
        from numpy.random import SeedSequence
        children = np.random.SeedSequence(1).spawn(2)
        node.resolve_topic_name('scan')
        compat.resolve_topic_name(node, 'scan')
        dharma_utils.ros.compat.resolve_topic_name(node, 'scan')
        check = Check(self.resolve_topic_name)
        from rclpy.exceptions import InvalidHandle
        """
    )
    problems = py38_problems(text, ast.parse(text), 'z.py')
    assert _lines(problems) == [3, 4, 5, 8, 9], '\n'.join(problems)
    joined = '\n'.join(problems)
    assert 'default_rngs' in joined and 'compat.resolve_topic_name' in joined
    assert 'compat.InvalidHandle' in joined  # Foxy has it in rclpy.handle


def test_docstrings_are_one_line(tmp_path):
    (tmp_path / 'pkg').mkdir()
    module = tmp_path / 'pkg' / 'mod.py'
    module.write_text('"""Doc."""\n\n\ndef f():\n    """Return 1."""\n    return 1\n')
    assert not check_package(tmp_path / 'pkg', foxy=False)
    module.write_text('"""Doc."""\n\n\ndef f():\n    """\n    Return 1.\n\n    More.\n    """\n')
    assert check_package(tmp_path / 'pkg', foxy=False) == [
        'mod.py:5 docstring of more than one line, shorten it'
    ]
