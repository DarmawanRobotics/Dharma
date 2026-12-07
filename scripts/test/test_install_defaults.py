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
    assert 'external.repos' not in function('setup.sh', 'install_repos')
    assert 'external.repos' not in function('setup.sh', 'check_repos')
    assert 'external.repos' in function('setup.sh', 'install_external')
    assert 'external' not in array('setup.sh', 'DEFAULT_INSTALL')
    assert 'external' in array('setup.sh', 'ALL')


def test_the_external_packages_come_after_their_sdk_and_before_the_build():
    names = array('setup.sh', 'ALL')
    assert names.index('livox') < names.index('external') < names.index('rosdep')
