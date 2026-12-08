"""Fixtures of the node tests: one ROS context per test, the rig closed afterwards."""

from __future__ import annotations

import pytest
from rclpy.parameter import Parameter
from rig import Rig

from dharma_utils.ros import compat

TIMER_TOO = ('test_estop', 'test_fast_lane', 'test_release', 'test_remote')


def pytest_generate_tests(metafunc):
    """Run the sticks and e-stop tests with the ingress thread and with the timer alone."""
    module = metafunc.module.__name__.rsplit('.', 1)[-1]
    if 'rig' in metafunc.fixturenames and module in TIMER_TOO:
        metafunc.parametrize('rig', [True, False], ids=['thread', 'timer'], indirect=True)


@pytest.fixture
def ros():
    compat.init()
    yield
    compat.try_shutdown()


@pytest.fixture
def rig(ros, request, tmp_path):
    name = request.node.name.replace('[', '_').replace(']', '').replace('-', '_')
    threaded = getattr(request, 'param', True)
    overrides = () if threaded else (Parameter('link.ingress_thread', value=False),)
    made = Rig(f'b{abs(hash(name)) % 10**8}', tmp_path, overrides)
    yield made
    made.close()
