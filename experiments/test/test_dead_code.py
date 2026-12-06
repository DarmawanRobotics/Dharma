from __future__ import annotations

from pathlib import Path

from common import dead_code


def write(file: Path, text: str) -> None:
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_text(text)


def fake_stack(tmp_path: Path) -> Path:
    utils = tmp_path / 'dharma_utils' / 'dharma_utils'
    write(
        utils / 'math' / '__init__.py',
        "from dharma_utils.math.angles import wrap, unused\n__all__ = ['unused', 'wrap']\n",
    )
    write(utils / 'math' / 'angles.py', 'def wrap(a):\n    return a\n\ndef unused():\n    pass\n')
    return utils


def test_a_public_name_nobody_calls_is_reported(tmp_path):
    utils = fake_stack(tmp_path)
    write(tmp_path / 'node' / 'node.py', 'from dharma_utils.math import wrap\nwrap(1.0)\n')
    assert dead_code.unused_names(utils, [tmp_path]) == ['math.unused']


def test_the_own_module_the_exports_and_tests_are_not_callers(tmp_path):
    utils = fake_stack(tmp_path)
    write(
        utils / 'math' / 'angles.py',
        'def wrap(a):\n    return unused(a)\n\ndef unused(a):\n    pass\n',
    )
    write(tmp_path / 'dharma_utils' / 'test' / 'test_math.py', 'from x import unused, wrap\n')
    write(tmp_path / 'node' / 'test' / 'test_node.py', 'unused()\nwrap()\n')
    assert dead_code.unused_names(utils, [tmp_path]) == ['math.unused', 'math.wrap']


def test_another_module_of_dharma_utils_is_a_caller(tmp_path):
    utils = fake_stack(tmp_path)
    write(
        utils / 'robot' / 'profile.py',
        'from dharma_utils.math import unused, wrap\nwrap(unused())\n',
    )
    assert dead_code.unused_names(utils, [tmp_path]) == []


def test_an_attribute_use_is_a_caller(tmp_path):
    utils = fake_stack(tmp_path)
    write(tmp_path / 'node.py', 'import dharma_utils.math as m\nm.wrap(m.unused())\n')
    assert dead_code.unused_names(utils, [tmp_path]) == []


def test_a_module_import_and_its_attribute_is_a_caller(tmp_path):
    utils = fake_stack(tmp_path)
    write(tmp_path / 'node.py', 'import dharma_utils.math\ndharma_utils.math.wrap(1.0)\n')
    assert dead_code.unused_names(utils, [tmp_path]) == ['math.unused']


def test_the_same_name_on_another_object_is_not_a_caller(tmp_path):
    utils = fake_stack(tmp_path)
    write(tmp_path / 'node.py', 'import rclpy\nnode.wrap()\npose.unused\nwrap = 1\nwrap\n')
    write(tmp_path / 'other.py', 'from numpy import unused\nunused()\n')
    assert dead_code.unused_names(utils, [tmp_path]) == ['math.unused', 'math.wrap']


def test_an_aliased_import_is_a_caller(tmp_path):
    utils = fake_stack(tmp_path)
    write(tmp_path / 'node.py', 'from dharma_utils.math import wrap as _wrap\n_wrap(1.0)\n')
    assert dead_code.unused_names(utils, [tmp_path]) == ['math.unused']


def test_an_import_alone_is_not_a_caller(tmp_path):
    utils = fake_stack(tmp_path)
    write(tmp_path / 'node.py', 'from dharma_utils.math import unused, wrap\nwrap(1.0)\n')
    assert dead_code.unused_names(utils, [tmp_path]) == ['math.unused']


def test_a_reader_of_a_re_export_is_a_caller(tmp_path):
    utils = fake_stack(tmp_path)
    core = tmp_path / 'pkg' / 'pkg' / 'core'
    write(core / 'sep.py', "from dharma_utils.math import unused, wrap\n__all__ = ['unused']\n")
    write(core / 'guard.py', 'from pkg.core.sep import unused\nunused()\n')
    write(core / 'field.py', 'from .sep import wrap\nwrap()\n')
    assert dead_code.unused_names(utils, [tmp_path]) == []


def test_a_relative_import_inside_dharma_utils_is_a_caller(tmp_path):
    utils = fake_stack(tmp_path)
    write(utils / 'math' / 'hold.py', 'from .angles import wrap\nwrap(1.0)\n')
    write(utils / 'robot' / 'profile.py', 'from ..math.angles import unused\nunused()\n')
    assert dead_code.unused_names(utils, [tmp_path]) == []


def test_an_allowed_entry_that_is_stale_is_reported():
    allowed = {'math.wrap': 'r', 'math.unused': 'r', 'math.gone': 'r'}
    public = {'math.wrap', 'math.unused'}
    assert dead_code.stale_allowed(allowed, ['math.unused'], public) == [
        'math.gone: not a public name',
        'math.wrap: has a caller',
    ]


def test_every_allowed_entry_is_a_public_name_without_a_caller():
    utils = dead_code.utils_package()
    public = set(dead_code.public_names(utils).values())
    unused = dead_code.unused_names(utils, dead_code.scan_roots(utils))
    listed = {**dead_code.ALLOWED, **dead_code.REMOVE}
    stale = dead_code.stale_allowed(listed, unused, public)
    assert not stale, f'stale entries of ALLOWED or REMOVE (delete them there): {stale}'


def test_every_public_dharma_utils_name_has_a_caller_in_the_stack():
    utils = dead_code.utils_package()
    unused = dead_code.unused_names(utils, dead_code.scan_roots(utils))
    new = sorted(set(unused) - set(dead_code.ALLOWED) - set(dead_code.REMOVE))
    assert not new, f'public dharma_utils names without a caller (remove them or allow): {new}'
