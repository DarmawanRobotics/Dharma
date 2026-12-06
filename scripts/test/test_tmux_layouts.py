"""scripts/tmux: every layout that starts perception says whether the tag nodes run."""

from __future__ import annotations

from pathlib import Path
import re

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
TMUX = ROOT / 'scripts' / 'tmux'


def perception_commands(name: str) -> list[str]:
    layout = yaml.safe_load((TMUX / name).read_text())
    commands = [
        pane.get('shell_command', '') if isinstance(pane, dict) else str(pane)
        for window in layout['windows']
        for pane in window.get('panes', [])
    ]
    return [c for c in commands if 'perception.launch.py' in c]


@pytest.mark.parametrize(('name', 'value'), [('robot.yaml', 'true'), ('sim.yaml', 'false')])
def test_perception_pane_passes_fiducials(name, value):
    # dharma_perception's own default may change: the layout states what it needs.
    commands = perception_commands(name)
    assert commands, name
    for command in commands:
        assert re.findall(r'\bfiducials:=(\S+)', command) == [value], command


def test_robot_layout_starts_what_the_robot_file_describes():
    # robot_bringup.tmux resolves the robot file, the estimator and the derived parameters as
    # robot.launch.py does, so no pane gets the plain robot or stack file or a fixed estimator.
    layout = yaml.safe_load((TMUX / 'robot.yaml').read_text())
    assert layout['environment']['ODOMETRY'] == ''  # empty: robot.odometry.method of the file
    assert 'python3 -m robot_bringup.tmux' in layout['setup']
    assert 'BRINGUP_ARGS=' not in layout['setup'] and 'stack.yaml' not in layout['setup']
    commands = [
        pane['shell_command']
        for window in layout['windows']
        for pane in window['panes']
        if 'ros2 launch dharma_' in pane.get('shell_command', '')
    ]
    assert commands and all('$BRINGUP_ARGS' in c for c in commands), commands
    odometry = next(c for c in commands if 'odometry.launch.py' in c)
    assert '$ODOMETRY_ARGS' in odometry and 'method:=' not in odometry, odometry
