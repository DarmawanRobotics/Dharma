"""Fixtures of the launch tests: stub package shares and a hermetic environment."""

from __future__ import annotations

import pytest
from stub_product import HEALTH, PRODUCT, PRODUCT_ROOT, SIM_STACK, STUB
import yaml

from dharma_bringup import launch_utils, stack


@pytest.fixture(autouse=True)
def hermetic(monkeypatch):
    """Unset the environment variables robot() reads, so the caller's environment is ignored."""
    for variable, _, _ in launch_utils.ARGUMENTS.values():
        if variable:
            monkeypatch.delenv(variable, raising=False)


@pytest.fixture
def packages(tmp_path, monkeypatch):
    """Serve the stub product from the test tree and the other packages from stub shares."""

    def share(package, *path):
        # The simulated robot of dharma_sim is the stub product's robot file.
        if package == PRODUCT or (package, *path) == (stack.SIM[0], 'config', 'robot.yaml'):
            return str(PRODUCT_ROOT.joinpath(*path))
        root = tmp_path / 'share' / package
        (root / 'launch').mkdir(parents=True, exist_ok=True)
        target = root.joinpath(*path)
        if package.startswith('dharma_') and target.suffix == '.py':
            target.write_text(STUB)
        if package == 'dharma_health' and target.name == 'health_params.yaml':
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(yaml.safe_dump({stack.HEALTH_NODE: {'ros__parameters': HEALTH}}))
        if (package, *path) == SIM_STACK and not target.exists():  # empty unless a test writes it
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text('{}\n')
        return str(target)

    monkeypatch.setattr(launch_utils, 'share', share)
    return tmp_path


@pytest.fixture
def product_file(packages, monkeypatch):
    """Serve config/bringup.yaml of the stub product from data written by the test."""
    path = packages / 'bringup.yaml'
    served = launch_utils.share

    def share(package, *parts):
        if package == PRODUCT and parts == ('config', 'bringup.yaml'):
            return str(path)
        return served(package, *parts)

    monkeypatch.setattr(launch_utils, 'share', share)
    return lambda data: path.write_text(yaml.safe_dump(data))
