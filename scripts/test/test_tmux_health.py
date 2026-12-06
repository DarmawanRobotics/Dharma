"""scripts/tmux/robot.yaml: health started without robot.launch.py keeps its sensor watch."""

from __future__ import annotations

from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / 'src' / 'robot_bringup' / 'config'
HEALTH = 'health_monitor_node'


def health_pane() -> str:
    """Return the shell command of the tmux robot layout's health window."""
    layout = yaml.safe_load((ROOT / 'scripts' / 'tmux' / 'robot.yaml').read_text())
    window = next(w for w in layout['windows'] if w['window_name'] == 'health')
    return window['panes'][0]['shell_command']


def test_the_stack_file_keeps_the_health_watch_of_the_lidar():
    # The tmux layout passes stack.yaml straight to health.launch.py: nothing derives the LiDAR
    # and odometry entries there, so the stack file must leave dharma_health's defaults in place
    # or list the robot file's LiDAR itself.
    setup = yaml.safe_load((ROOT / 'scripts' / 'tmux' / 'robot.yaml').read_text())['setup']
    assert 'params_file:=$BRINGUP_CONFIG/stack.yaml' in setup
    assert 'health.launch.py $BRINGUP_ARGS' in health_pane()
    stack = yaml.safe_load((CONFIG / 'stack.yaml').read_text())
    health = stack[HEALTH]['ros__parameters']
    robot = yaml.safe_load((CONFIG / 'robot.yaml').read_text())['/**']['ros__parameters']
    sensors = robot['robot']['sensors']
    lidar = sensors['lidar'][sensors['lidars'][0]]['topic']
    topics = health.get('sensors', {}).get('topics')
    rules = health.get('degradation', {}).get('rules')
    assert topics is None or any(t.partition(':')[0] == lidar for t in topics), topics
    assert rules is None or f'sensor:{lidar}=0.5' in rules, rules
