"""scripts/tmux/robot.yaml: health started without robot.launch.py gets its derived watch."""

from __future__ import annotations

from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]


def test_health_gets_the_files_robot_launch_derives():
    # The tmux layout starts health.launch.py with the files robot_bringup.tmux resolves, which
    # hold the sensor and odometry watch robot.launch.py derives from the robot file.
    layout = yaml.safe_load((ROOT / 'scripts' / 'tmux' / 'robot.yaml').read_text())
    window = next(w for w in layout['windows'] if w['window_name'] == 'health')
    assert 'health.launch.py $BRINGUP_ARGS' in window['panes'][0]['shell_command']
    assert 'eval "$BRINGUP_ENV"' in layout['setup'] and 'robot_bringup.tmux' in layout['setup']
