"""The packages fixture of the launch tests: this package from source, the others as stubs."""

from __future__ import annotations

from pathlib import Path
import shutil

from launch_helpers import DEFAULT, MEASURED_ROBOT, ROOT, STUB, real_share
import pytest

from robot_bringup import launch_utils, stack

HEALTH_FILE = ('dharma_health', 'health_params.yaml')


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
        # The installed estimator presets and dharma_health's defaults, as the launch reads them.
        real = 'presets' in path or (package, target.name) == HEALTH_FILE
        installed = Path(real_share(package)).joinpath(*path) if real else None
        if installed is not None and installed.is_file() and not target.exists():  # kept edits
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(installed, target)
        if package == stack.SIM[0] and target.name == 'robot.yaml':  # the simulated robot
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(MEASURED_ROBOT, target)
        return str(target)

    monkeypatch.setattr(launch_utils, 'share', share)
    monkeypatch.setitem(DEFAULT, 'robot_params', template_robot)  # the template, measured
    return tmp_path
