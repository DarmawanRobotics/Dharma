"""dharma_sim is imported only by sim(): a robot without the simulator still runs robot()."""

from __future__ import annotations

import importlib
import sys

import pytest

from dharma_bringup import bringup, launch_utils
from dharma_bringup import launch as product_launch


@pytest.fixture
def without_dharma_sim(tmp_path, monkeypatch):
    """Return dharma_bringup.launch imported again while dharma_sim cannot be imported."""
    for name in [m for m in sys.modules if m == 'dharma_sim' or m.startswith('dharma_sim.')]:
        monkeypatch.delitem(sys.modules, name)
    monkeypatch.setitem(sys.modules, 'dharma_sim', None)  # import dharma_sim: ImportError
    monkeypatch.setattr(launch_utils, 'share', lambda *path: str(tmp_path.joinpath(*path)))
    yield importlib.reload(product_launch)  # a top-level import of dharma_sim fails here
    monkeypatch.undo()
    importlib.reload(product_launch)


def test_robot_does_not_need_dharma_sim(without_dharma_sim):
    names = {a.name for a in without_dharma_sim.robot('my_bringup').get_launch_arguments()}
    assert {'site', 'sites_dir'} <= names


def test_sim_without_dharma_sim_names_the_package(without_dharma_sim):
    with pytest.raises(bringup.BringupError, match="package 'dharma_sim' is not built"):
        without_dharma_sim.sim('my_bringup')
