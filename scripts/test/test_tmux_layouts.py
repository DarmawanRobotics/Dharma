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
