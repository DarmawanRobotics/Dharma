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


def test_vendor_setup_is_empty_or_an_absolute_file(tmp_path):
    folder = tmp_path / 'm20'
    folder.mkdir()
    (folder / 'robot.yaml').write_text('')
    setup = tmp_path / 'vendor_ws' / 'install' / 'setup.bash'
    env = tmp_path / 'robot.env'
    for vendor, ok in (('', True), ('vendor_ws/setup.bash', False), (setup, False)):
        env.write_text(f'DHARMA_ROBOT_CONFIG={folder}\nVENDOR_SETUP={vendor}\n')
        problem = bash(f'config_problem "{env}"')
        assert (problem == '') == ok, (vendor, problem)
        assert ok or 'VENDOR_SETUP' in problem
    setup.parent.mkdir(parents=True)
    setup.write_text('')
    assert bash(f'config_problem "{env}"') == ''


def lines(text: str) -> dict:
    """Return name -> value of the VAR=value lines (comments left out)."""
    return dict(line.split('=', 1) for line in text.splitlines() if '=' in line and line[0] != '#')


def test_paths_given_at_install_are_written_absolute(tmp_path):
    (tmp_path / 'robots' / 'm20').mkdir(parents=True)
    script = (
        f'cd "{tmp_path}" && DHARMA_ROBOT_CONFIG=robots/m20/ '
        "VENDOR_SETUP='~/ws/install/setup.bash' env_template"
    )
    values = lines(bash(script, home=str(tmp_path / 'home')))
    assert values['DHARMA_ROBOT_CONFIG'] == f'{tmp_path}/robots/m20'
    assert values['VENDOR_SETUP'] == f'{tmp_path}/home/ws/install/setup.bash'
    assert lines(bash('env_template'))['VENDOR_SETUP'] == ''


def test_a_new_environment_file_keeps_the_values_of_the_old_service(tmp_path):
    old = tmp_path / 'old.env'
    old.write_text(
        'ROS_DISTRO=humble\nROS_DOMAIN_ID=7\nROBOT_DRIVER=m20_driver\nSITE="plant"\n'
        '# ODOMETRY=fast_lio\nexport ROBOT_NS=m20\nCUSTOM=1\nDHARMA_ROBOT_CONFIG=/old\n'
    )
    text = bash(f'DHARMA_ROBOT_CONFIG=/robots/m20 env_template "{old}"')
    values = lines(text)
    assert values['ROS_DISTRO'] == 'jazzy'  # this computer's
    assert values['ROS_DOMAIN_ID'] == '7'
    assert values['ROBOT_DRIVER'] == 'm20_driver'
    assert values['SITE'] == 'plant'
    assert values['DHARMA_ROBOT_CONFIG'] == '/robots/m20'  # given at install
    assert values['export ROBOT_NS'] == 'm20' and values['CUSTOM'] == '1'
    assert f'# from {old}' in text
    assert 'ODOMETRY' not in values
    seeded = lines(bash(f'env_template "{old}"'))
    assert seeded['DHARMA_ROBOT_CONFIG'] == '/old'  # none given: the old file's


STUBS = {
    'systemctl': 'printf "systemctl %s\\n" "$*" >> "$FAKE/calls.log"\n',
    'sudo': '"$@"\n',
    'id': 'if [ "$1" = -u ]; then echo 1000; else /usr/bin/id "$@"; fi\n',  # not root: sudo
}


def install_service(tmp_path: Path, legacy: bool) -> str:
    """Run install_service with SERVICE_ROOT=tmp_path/root, systemctl and sudo stubbed."""
    stubs = tmp_path / 'bin'
    stubs.mkdir()
    for name, body in STUBS.items():
        (stubs / name).write_text('#!/usr/bin/env bash\n' + body)
        (stubs / name).chmod(0o755)
    root = tmp_path / 'root'
    (root / 'etc' / 'systemd' / 'system').mkdir(parents=True)
    if legacy:
        (root / 'etc' / 'systemd' / 'system' / 'robot_bringup.service').write_text('[Unit]\n')
        (root / 'etc' / 'robot_bringup').mkdir()
        (root / 'etc' / 'robot_bringup' / 'robot.env').write_text('ROBOT_DRIVER=m20\nSITE=a\n')
    script = f'SERVICE_ROOT="{root}" && source "{PROVISION}" && install_service'
    subprocess.run(
        ['bash', '-c', script],
        capture_output=True,
        text=True,
        env={'HOME': str(tmp_path), 'PATH': f'{stubs}:/usr/bin:/bin', 'FAKE': str(tmp_path),
             'ROS_DISTRO': 'jazzy', 'SERVICE_ROOT': str(root)},
        check=True,
    )  # fmt: skip
    calls = tmp_path / 'calls.log'
    return calls.read_text() if calls.exists() else ''


def test_install_service_replaces_the_robot_bringup_service(tmp_path):
    calls = install_service(tmp_path, legacy=True)
    assert 'systemctl disable --now robot_bringup.service' in calls.splitlines()
    assert 'systemctl enable dharma.service' in calls.splitlines()
    root = tmp_path / 'root' / 'etc'
    values = lines((root / 'dharma' / 'robot.env').read_text())
    assert values['ROBOT_DRIVER'] == 'm20' and values['SITE'] == 'a'
    unit = (root / 'systemd' / 'system' / 'dharma.service').read_text()
    assert 'dharma_bringup robot.launch.py' in unit


def test_install_service_without_an_old_service(tmp_path):
    calls = install_service(tmp_path, legacy=False)
    assert 'robot_bringup' not in calls
    text = (tmp_path / 'root' / 'etc' / 'dharma' / 'robot.env').read_text()
    assert '# from' not in text and lines(text)['ROBOT_DRIVER'] == ''
