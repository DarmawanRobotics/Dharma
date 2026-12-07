"""Fixtures of the node tests: one ROS context per test, the rig closed afterwards."""

from __future__ import annotations

import pytest
from rig import Rig

from dharma_utils.ros import compat


@pytest.fixture
def ros():
    compat.init()
    yield
    compat.try_shutdown()


@pytest.fixture
def rig(ros, request, tmp_path):
    name = request.node.name.replace('[', '_').replace(']', '').replace('-', '_')
    made = Rig(f'b{abs(hash(name)) % 10**8}', tmp_path)
    yield made
    made.close()
