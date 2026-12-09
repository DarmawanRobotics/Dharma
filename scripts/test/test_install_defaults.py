"""scripts/provision.sh and setup.sh: the default install builds no vendor SDK or package."""

from __future__ import annotations

from pathlib import Path
import re

import pytest

ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = ROOT / 'scripts'


def array(script: str, name: str) -> list[str]:
    """Return the words of the bash array name=(...) in scripts/<script>."""
    found = re.search(rf'^{name}=\(([^)]*)\)', (SCRIPTS / script).read_text(), re.MULTILINE)
    assert found, f'{script}: no {name}=(...)'
    return found.group(1).split()


def function(script: str, name: str) -> str:
    """Return the body of the bash function name in scripts/<script>."""
    text = (SCRIPTS / script).read_text()
    body = text[text.index(f'{name}() {{') :]
    return body[: body.index('\n}\n')]


@pytest.mark.parametrize('script', ['provision.sh', 'setup.sh'])
def test_the_default_install_builds_no_livox_sdk(script):
    # Livox-SDK2 is for a robot with a Livox LiDAR only: 'install livox' opts in.
    assert 'livox' not in array(script, 'DEFAULT_INSTALL')
    assert 'livox' in array(script, 'ALL')


def test_the_default_install_imports_no_external_package():
    # external.repos (livox_ros_driver2, FAST_LIO) needs Livox-SDK2: 'install external' opts in.
    assert 'repos' not in array('setup.sh', 'ALL')  # the stack is in src/dharma: nothing to import
    assert 'external.repos' in function('setup.sh', 'install_external')
    assert 'external' not in array('setup.sh', 'DEFAULT_INSTALL')
    assert 'external' in array('setup.sh', 'ALL')


def test_the_external_packages_come_after_their_sdk_and_before_the_build():
    names = array('setup.sh', 'ALL')
    assert names.index('livox') < names.index('external') < names.index('rosdep')


def test_fast_lio_alone_is_opt_in_and_comes_before_the_build():
    # FAST_LIO without livox_ros_driver2 (a LiDAR that is not a Livox): 'install fast_lio'.
    assert 'fast_lio' not in array('setup.sh', 'DEFAULT_INSTALL')
    names = array('setup.sh', 'ALL')
    assert names.index('external') < names.index('fast_lio') < names.index('rosdep')
    assert 'external.repos' in function('setup.sh', 'install_fast_lio')
