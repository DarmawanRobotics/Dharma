"""The packages fixture of the launch tests: this package from source, the others as stubs."""

from __future__ import annotations

from pathlib import Path
import shutil

from launch_helpers import DEFAULT, HEALTH, MEASURED_ROBOT, ROOT, STUB, real_share
import pytest
import yaml

from robot_bringup import launch_utils, stack


@pytest.fixture
def packages(tmp_path, monkeypatch, template_robot):
    """Serve robot_bringup from the source tree and the other packages from stub shares."""

    def share(package, *path):
        if package == launch_utils.PACKAGE:
            return str(ROOT.joinpath(*path))
        root = tmp_path / 'share' / package
        (root / 'launch').mkdir(parents=True, exist_ok=True)
        target = root.joinpath(*path)
        if package.startswith('dharma_') and target.suffix == '.py':
            target.write_text(STUB)
        installed = Path(real_share(package)).joinpath(*path) if 'presets' in path else None
        if installed is not None and installed.is_file():  # the estimator preset
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(installed, target)
        if package == 'dharma_health' and target.name == 'health_params.yaml':
            target.parent.mkdir(parents=True, exist_ok=True)
            section = f'/**/{stack.HEALTH_NODE}'  # dharma_health keys its defaults '/**/<node>'
            target.write_text(yaml.safe_dump({section: {'ros__parameters': HEALTH}}))
        if package == stack.SIM[0] and target.name == 'robot.yaml':  # the simulated robot
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(MEASURED_ROBOT, target)
        return str(target)

    monkeypatch.setattr(launch_utils, 'share', share)
    monkeypatch.setitem(DEFAULT, 'robot_params', template_robot)  # the template, measured
    return tmp_path
