"""scripts/provision.sh: the boot service's environment leaves the launch defaults alone."""

from __future__ import annotations

from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2]
PROVISION = ROOT / 'scripts' / 'provision.sh'
# Launch arguments whose defaults live in the launch (Options, config/bringup.yaml).
DEFAULTED = ('ROBOT_NS', 'ODOMETRY', 'SITES_DIR')


def bash(script: str) -> str:
    """Return the output of script run with provision.sh sourced."""
    result = subprocess.run(
        ['bash', '-c', f'source "{PROVISION}" && {script}'],
        capture_output=True,
        text=True,
        env={'HOME': '/home/robot', 'PATH': '/usr/bin:/bin', 'ROS_DISTRO': 'jazzy'},
        check=True,
    )
    return result.stdout


def test_the_template_sets_no_launch_default():
    lines = bash('env_template').splitlines()
    for name in DEFAULTED:
        assert not [line for line in lines if line.startswith(f'{name}=')], name
        assert [line for line in lines if line.startswith(f'# {name}=')], name  # an example


def test_a_file_that_sets_a_launch_default_is_named(tmp_path):
    env = tmp_path / 'robot.env'
    env.write_text('ROS_DOMAIN_ID=0\nROBOT_NS=lite3\nSITES_DIR=/home/robot/sites\n# ODOMETRY=x\n')
    assert bash(f'env_launch_defaults "{env}"').split() == ['ROBOT_NS', 'SITES_DIR']
    env.write_text('ROS_DOMAIN_ID=0\nROBOT_DRIVER=\n')
    assert bash(f'env_launch_defaults "{env}"').split() == []
    assert bash(f'env_launch_defaults "{tmp_path}/missing.env"').split() == []
