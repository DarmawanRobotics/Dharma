"""The test rig builds its fake stack only while its executor is not spinning (Foxy crashes)."""

from __future__ import annotations

import pytest
from rig import FakeMux, FakeNavigation, FakeRoutes
from std_srvs.srv import Trigger


def test_helper_refuses_entities_while_spinning(rig):
    with pytest.raises(RuntimeError, match='paused'):
        rig.helper.create_service(Trigger, 'late', lambda _req, res: res)


def test_helper_takes_entities_while_paused(rig):
    with rig.paused():
        rig.helper.create_service(Trigger, 'late', lambda _req, res: res)
    assert rig.spinner.thread.is_alive()


def test_fakes_build_while_paused(rig, tmp_path):
    FakeMux(rig)
    FakeNavigation(rig)
    FakeRoutes(rig, tmp_path)
    _, welcome = rig.connect()
    assert 'nav_start' in welcome['commands']
