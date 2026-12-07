"""The bringup's own launch arguments as Options: each word is checked, not guessed."""

from __future__ import annotations

import pytest

from dharma_bringup import bringup, launch_utils


def options(**arguments):
    """Return the Options of the declared defaults and arguments of robot()."""
    values = {name: default for name, (_, default, _) in launch_utils.ARGUMENTS.items()}
    values.update(arguments)
    return launch_utils._options(values.__getitem__, 'robot.yaml', sim=False)


def test_docking_takes_the_words_of_a_flag():
    assert options().docking is False
    assert options(docking='on').docking is True
    assert options(docking='off').docking is False


def test_an_unknown_docking_word_is_an_error():
    with pytest.raises(bringup.BringupError, match='docking'):
        options(docking='maybe')


def test_stack_ns_is_a_namespace_without_slashes():
    assert options().stack_ns == ''  # the root
    assert options(stack_ns='/fleet/r1/').stack_ns == 'fleet/r1'


def test_an_invalid_stack_ns_is_an_error():
    with pytest.raises(bringup.BringupError, match=r'stack_ns:=.*not a valid ROS namespace'):
        options(stack_ns='r 1')
