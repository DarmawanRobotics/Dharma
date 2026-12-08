"""scripts/provision.sh: the boot service launches the robot config folder of its environment."""

from __future__ import annotations

from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2]
PROVISION = ROOT / 'scripts' / 'provision.sh'
# Launch arguments whose defaults live in the launch (Options, config/bringup.yaml).
DEFAULTED = ('ROBOT_NS', 'ODOMETRY', 'SITES_DIR')


def bash(script: str, home: str = '/home/robot') -> str:
    """Return the output of script run with provision.sh sourced."""
    result = subprocess.run(
        ['bash', '-c', f'source "{PROVISION}" && {script}'],
        capture_output=True,
        text=True,
        env={'HOME': home, 'PATH': '/usr/bin:/bin', 'ROS_DISTRO': 'jazzy'},
        check=True,
    )
    return result.stdout


def test_the_environment_file_sets_no_launch_default():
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


def test_the_service_launches_the_folder_of_the_environment_file():
    unit = bash('service_unit')
    assert 'EnvironmentFile=-/etc/dharma/robot.env' in unit
    start = next(line for line in unit.splitlines() if line.startswith('ExecStart='))
    # $$: a literal $ for systemd, so bash reads the variables of the environment file
    assert start.endswith(
        'exec ros2 launch dharma_bringup robot.launch.py config:="$$DHARMA_ROBOT_CONFIG"\''
    )
    vendor = start.index('$$VENDOR_SETUP')
    assert start.index('/opt/ros/jazzy/setup.bash') < vendor < start.index('install/setup.bash')
    lines = bash('env_template').splitlines()
    assert 'DHARMA_ROBOT_CONFIG=' in lines and 'VENDOR_SETUP=' in lines


def test_the_robot_config_folder_of_the_environment_file_is_checked(tmp_path):
    env = tmp_path / 'robot.env'
    env.write_text('ROS_DOMAIN_ID=0\nDHARMA_ROBOT_CONFIG=\n')
    assert 'set DHARMA_ROBOT_CONFIG' in bash(f'config_problem "{env}"')
    env.write_text('DHARMA_ROBOT_CONFIG=robots/m20\n')
    assert 'an absolute path' in bash(f'config_problem "{env}"')
    folder = tmp_path / 'robots' / 'm20'
    env.write_text(f'DHARMA_ROBOT_CONFIG="{folder}"\n')
    assert 'no robot.yaml' in bash(f'config_problem "{env}"')
    folder.mkdir(parents=True)
    (folder / 'robot.yaml').write_text('')
    assert bash(f'config_problem "{env}"') == ''
    env.write_text('DHARMA_ROBOT_CONFIG=~/robots/m20\n')  # systemd expands no ~
    assert 'an absolute path' in bash(f'config_problem "{env}"', home=str(tmp_path))
