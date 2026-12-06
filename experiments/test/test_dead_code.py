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


def test_every_public_dharma_utils_name_has_a_caller_in_the_stack():
    utils = dead_code.utils_package()
    unused = dead_code.unused_names(utils, dead_code.scan_roots(utils))
    new = sorted(set(unused) - set(dead_code.ALLOWED))
    assert not new, f'public dharma_utils names without a caller (remove them or allow): {new}'
