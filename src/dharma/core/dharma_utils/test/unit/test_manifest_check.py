from __future__ import annotations

import sys
import textwrap

from dharma_utils.testing import check_manifest
from dharma_utils.testing.manifest import stdlib_modules

MANIFEST = """<?xml version="1.0"?>
<package format="3">
  <name>demo</name>
  <version>0.0.0</version>
  <description>demo</description>
  <maintainer email="a@b.c">a</maintainer>
  <license>Apache-2.0</license>
{depends}
  <export>
    <build_type>ament_python</build_type>
{export}
  </export>
</package>
"""


def _package(root, depends=(), files=None, export=''):
    """Write a package: depends are 'tag key' or 'tag key condition', files map path to source."""
    lines = []
    for depend in depends:
        tag, key, *condition = depend.split(' ', 2)
        attribute = f' condition="{condition[0]}"' if condition else ''
        lines.append(f'  <{tag}{attribute}>{key}</{tag}>')
    manifest = MANIFEST.format(depends='\n'.join(lines), export=export)
    (root / 'package.xml').write_text(manifest)
    for name, text in {'demo/__init__.py': '', **(files or {})}.items():
        target = root / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(textwrap.dedent(text).lstrip('\n'))
    return root


NODE = """
    from __future__ import annotations

    import os
    import numpy as np
    from sensor_msgs.msg import LaserScan
    import yaml, cv2
    from scipy.ndimage import label
    import rclpy.node
    from ruamel.yaml import YAML
    from demo.core import thing
    from . import sibling
    import serial
"""


def test_undeclared_imports_name_the_key_to_declare(tmp_path):
    root = _package(tmp_path, files={'demo/node.py': NODE})
    assert check_manifest(root) == [
        'demo/node.py:4 imports numpy: package.xml does not declare python3-numpy',
        'demo/node.py:5 imports sensor_msgs.msg: package.xml does not declare sensor_msgs',
        'demo/node.py:6 imports yaml: package.xml does not declare python3-yaml',
        'demo/node.py:6 imports cv2: package.xml does not declare python3-opencv',
        'demo/node.py:7 imports scipy.ndimage: package.xml does not declare python3-scipy',
        'demo/node.py:8 imports rclpy.node: package.xml does not declare rclpy',
        'demo/node.py:9 imports ruamel.yaml: package.xml does not declare python3-ruamel.yaml',
        'demo/node.py:12 imports serial: package.xml does not declare serial',
    ]


def test_declared_imports_are_fine(tmp_path):
    depends = (
        'exec_depend python3-numpy', 'depend sensor_msgs', 'exec_depend python3-yaml',
        'exec_depend python3-opencv', 'depend python3-scipy', 'exec_depend rclpy',
        'exec_depend python3-ruamel.yaml', 'exec_depend python3-serial',
        'exec_depend robot_state_publisher', 'buildtool_depend ament_cmake',
    )  # fmt: skip
    root = _package(tmp_path, depends, {'demo/node.py': NODE})
    assert check_manifest(root) == []


def test_standard_library_is_known_without_the_list_of_python_310(tmp_path, monkeypatch):
    monkeypatch.delattr(sys, 'stdlib_module_names', raising=False)
    names = (
        'array', 'ast', 'curses', 'dataclasses', 'fcntl', 'importlib', 'itertools', 'json',
        'math', 'os', 'pathlib', 'struct', 'sys', 'termios', 'time', 'typing', 'xml', 'zlib',
    )  # fmt: skip
    assert set(names) <= stdlib_modules()
    assert not {'numpy', 'yaml', 'pytest', 'rclpy', 'dharma_utils'} & stdlib_modules()
    source = '\n'.join(f'import {name}' for name in names) + '\nimport xml.etree.ElementTree\n'
    root = _package(tmp_path, files={'demo/tools.py': source, 'setup.py': 'import setuptools\n'})
    assert check_manifest(root) == []


def test_test_imports_may_be_test_dependencies(tmp_path):
    files = {
        'demo/node.py': 'import yaml\n',
        'launch/demo.launch.py': 'from launch import LaunchDescription\n',
        'test/rig.py': 'import numpy\n',
        'test/unit/helper.py': '',
        'test/unit/test_node.py': """
            import pytest
            import yaml
            from rig import thing
            from helper import other
            from conftest import fixture
            from std_msgs.msg import String
        """,
        'test/conftest.py': '',
    }
    depends = ('test_depend python3-pytest', 'test_depend python3-yaml', 'test_depend std_msgs')
    root = _package(tmp_path, depends, files)
    assert check_manifest(root) == [
        'demo/node.py:1 imports yaml: package.xml does not declare python3-yaml'
        ' (test_depend only)',
        'launch/demo.launch.py:1 imports launch: package.xml does not declare launch',
        'test/rig.py:1 imports numpy: package.xml does not declare python3-numpy',
    ]


def test_a_module_named_like_a_dependency_does_not_hide_it(tmp_path):
    files = {
        'demo/launch.py': 'from launch import LaunchDescription\n',
        'launch/demo.launch.py': 'import launch\nimport tools\n',
        'launch/tools.py': '',
    }
    root = _package(tmp_path, files=files)
    assert check_manifest(root) == [
        'demo/launch.py:1 imports launch: package.xml does not declare launch',
        'launch/demo.launch.py:1 imports launch: package.xml does not declare launch',
    ]


def test_a_conditional_dependency_is_declared(tmp_path):
    depends = (
        'exec_depend tf2_ros_py $ROS_DISTRO != foxy',
        'exec_depend tf2_ros $ROS_DISTRO == foxy',
    )
    root = _package(tmp_path, depends, {'demo/tf.py': 'import tf2_ros\n'})
    assert check_manifest(root) == []


OPTIONAL = """
    try:
        from loguru import logger
        import scipy
    except ImportError:
        logger = None
        import fallback_lib


    def load():
        try:
            import cv2
        except (AttributeError, ModuleNotFoundError):
            return None
        try:
            import yaml
        except ValueError:
            return None
        return cv2, yaml
"""


def test_imports_guarded_by_import_error_are_optional(tmp_path):
    root = _package(tmp_path, ['exec_depend python3-scipy'], {'demo/sinks.py': OPTIONAL})
    assert check_manifest(root) == [
        'demo/sinks.py:6 imports fallback_lib: package.xml does not declare fallback_lib',
        'demo/sinks.py:15 imports yaml: package.xml does not declare python3-yaml',
    ]


REQUIRED = """
    def read(path):
        try:
            import cv2
        except ImportError as error:
            raise RuntimeError(f'{path}: needs OpenCV') from error
        return cv2.imread(path)


    try:
        import scipy
    except ModuleNotFoundError:
        print('scipy is missing')
        raise

    try:
        import yaml
    except ImportError:
        if strict:
            raise
        yaml = None
"""


def test_a_guard_that_raises_again_is_a_required_import(tmp_path):
    root = _package(tmp_path, files={'demo/pgm.py': REQUIRED})
    assert check_manifest(root) == [
        'demo/pgm.py:3 imports cv2: package.xml does not declare python3-opencv',
        'demo/pgm.py:10 imports scipy: package.xml does not declare python3-scipy',
    ]
    _package(tmp_path, ['exec_depend python3-opencv', 'exec_depend python3-scipy'])
    assert check_manifest(root) == []


def test_known_keys_that_nothing_imports_are_reported(tmp_path):
    depends = (
        'exec_depend python3-scipy', 'exec_depend python3-numpy', 'test_depend python3-opencv',
        'test_depend python3-pytest', 'exec_depend robot_state_publisher',
    )  # fmt: skip
    files = {'demo/node.py': 'import numpy\n', 'test/test_node.py': 'import demo\n'}
    root = _package(tmp_path, depends, files)
    assert check_manifest(root) == [
        'package.xml declares python3-opencv: nothing imports cv2',
        'package.xml declares python3-scipy: nothing imports scipy',
    ]
    (root / 'test' / 'test_node.py').unlink()
    (root / 'test').rmdir()
    assert 'package.xml declares python3-pytest: nothing imports pytest' in check_manifest(root)


EXCEPTION = '    <undeclared_import module="{module}">{reason}</undeclared_import>'
REASON = 'no rosdep key: apt install python3-loguru'
GUARDED = """
    try:
        from loguru import logger
    except ImportError:
        logger = None
"""


def test_a_module_without_rosdep_key_is_named_with_its_reason(tmp_path):
    files = {'demo/sinks.py': GUARDED}
    export = EXCEPTION.format(module='loguru', reason=REASON)
    root = _package(tmp_path, files=files, export=export)
    assert check_manifest(root) == []
    _package(tmp_path, files=files, export=EXCEPTION.format(module='loguru', reason=' '))
    assert check_manifest(root) == [
        'package.xml: undeclared_import of loguru gives no reason (how is it installed?)'
    ]
    _package(tmp_path, export=export)
    (root / 'demo' / 'sinks.py').unlink()
    assert check_manifest(root) == [
        'package.xml: undeclared_import of loguru, which nothing imports'
    ]


def test_such_a_module_is_excused_only_where_its_import_is_guarded(tmp_path):
    files = {'demo/sinks.py': GUARDED, 'demo/console.py': 'from loguru import logger\n'}
    root = _package(tmp_path, files=files)
    assert check_manifest(root) == [
        'demo/console.py:1 imports loguru: package.xml does not declare loguru'
    ]
    _package(tmp_path, files=files, export=EXCEPTION.format(module='loguru', reason=REASON))
    assert check_manifest(root) == [
        'demo/console.py:1 imports loguru: an undeclared_import must be guarded by'
        ' except ImportError'
    ]


def test_a_directory_without_manifest_is_a_problem(tmp_path):
    assert check_manifest(tmp_path) == [f'{tmp_path}: no package.xml']
