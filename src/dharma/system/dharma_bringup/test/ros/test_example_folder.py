"""robots/example against the built stack: the launch files, node names, the folder's files."""

from __future__ import annotations

import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

from example import EXAMPLE, PACKAGE_ROOT, example
import pytest
import yaml

from dharma_bringup import bringup, check, launch, stack
from dharma_bringup.params import node_sections
from dharma_utils.robot import MEASURED

# Overrides of robots/example that restate a package default on purpose (file, 'node:parameter').
RESTATED_ON_PURPOSE: set[tuple[str, str]] = set()


def load_launch(name: str):
    """Import dharma_bringup's launch/<name> as a module."""
    module_name = name.split('.', maxsplit=1)[0]
    spec = importlib.util.spec_from_file_location(module_name, PACKAGE_ROOT / 'launch' / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def argument_names(description) -> list[str]:
    """Return the launch argument names a launch description declares, in order."""
    return [a.name for a in description.get_launch_arguments()]


def console_nodes() -> dict[str, list[str]]:
    """Return package -> node names of every dharma.console entry point of the built stack."""
    out = {}
    for info in check.console_entries():
        out.setdefault(info['package'], []).extend(n['node'] for n in info['nodes'])
    return out


def sim_files() -> list[str]:
    """Return the stack files of sim.launch.py, in order; skip the test without dharma_sim."""
    files = check.sim_files(str(example()))
    if not files:  # a robot-only workspace: the simulator checks do not apply
        pytest.skip(f'{stack.SIM[0]} is not installed: the simulator checks need it')
    return files


def launched_sim_params() -> dict:
    """Return node -> section: what sim.launch.py merges, as dharma_bringup resolves it."""
    from dharma_bringup import launch_utils

    sim_files()  # skip, not fail, where dharma_sim or its stack file is missing
    defaults = {name: default for name, (_, default, _) in launch_utils.ARGUMENTS.items()}
    arg = {**defaults, 'robot_params': '', 'health': 'false'}.__getitem__  # health adds lists
    options, _, _ = launch_utils.resolve(arg, str(example()), sim=True)
    return node_sections(bringup.load_params(options.params_file))


def test_sim_files_are_the_files_the_simulator_launch_merges():
    # The checks below read sim_files(): this pins it to what dharma_bringup really merges.
    assert launched_sim_params() == bringup.merge_files(sim_files())


@pytest.mark.parametrize(
    ('name', 'build'), [('robot.launch.py', launch.robot), ('sim.launch.py', launch.sim)]
)
def test_the_launch_files_are_the_thin_ones_of_dharma_bringup(name, build):
    module = load_launch(name)
    expected = argument_names(build())
    assert argument_names(module.generate_launch_description()) == expected
    assert expected[0] == 'config'
    assert 'docking' in expected


def test_the_example_folder_holds_only_configuration():
    names = sorted(p.name for p in example().iterdir())
    assert names == ['bringup.yaml', 'robot.yaml', 'sim.yaml', 'sites', 'stack.yaml']
    # sites/ starts empty: the robot's mapping writes its sites there
    assert [p.name for p in (example() / 'sites').iterdir()] == ['.gitkeep']


def test_composition_node_names_match_the_packages():
    nodes = console_nodes()
    if not nodes:
        pytest.skip('no dharma.console entry point: the stack is not built')
    for name, (package, _, started) in stack.COMPONENTS.items():
        missing = sorted(set(started) - set(nodes.get(package, ())))
        assert not missing, f'{name}: {package} starts no node {missing}'
    every = {n for names in nodes.values() for n in names}
    package, _, separate = stack.SEPARATE  # started on its own; built or not in this workspace
    if package in nodes:
        assert sorted(set(separate) - set(nodes[package])) == []
    assert sorted(set(stack.known_sections()) - every - set(separate)) == []


def check_overrides(name: str, below: int, entries=None) -> None:
    """Fail when <name> of the example restates a default of the files below it."""
    entries = check.console_entries() if entries is None else entries
    if not entries:
        pytest.skip('no dharma.console entry point: the stack is not built')
    below_files = sim_files()[:below] if below else []  # the robot side needs no dharma_sim
    allowed = {entry for file, entry in RESTATED_ON_PURPOSE if file == name}
    assert check.restated(str(example() / name), below_files, allowed, entries) == []


@pytest.mark.parametrize(('name', 'below'), [('stack.yaml', 0), ('sim.yaml', 2)])
def test_shipped_overrides_differ_from_the_defaults(name, below):
    check_overrides(name, below)


def test_the_restated_check_finds_a_restated_default(tmp_path):
    if not check.console_entries():
        pytest.skip('no dharma.console entry point: the stack is not built')
    defaults = check.package_defaults()
    node = stack.HEALTH_NODE
    name, entry = next(iter(defaults[node].items()))
    file = tmp_path / 'stack.yaml'
    file.write_text(yaml.safe_dump({node: {'ros__parameters': {name: entry.default}}}))
    assert check.restated(str(file)) == [f'{node}:{name} restates the default']
    stale = check.restated(str(tmp_path / 'stack.yaml'), allowed={f'{node}:nope'})
    assert stale[-1].endswith('no longer does')


def hide_package(monkeypatch, package: str) -> list[dict]:
    """Make the ament index answer that package is not installed; return the other entries."""
    from ament_index_python import packages

    original = packages.get_package_share_directory
    entries = [info for info in check.console_entries() if info['package'] != package]

    def share(name, *args, **kwargs):
        if name == package:
            raise packages.PackageNotFoundError(name)
        return original(name, *args, **kwargs)

    monkeypatch.setattr(packages, 'get_package_share_directory', share)
    return entries


def test_without_dharma_sim_the_robot_checks_run_and_the_simulator_checks_skip(monkeypatch):
    entries = hide_package(monkeypatch, stack.SIM[0])  # a robot-only workspace, the M20 for one
    check_overrides('stack.yaml', 0, entries)  # the robot side reads no simulator file
    for step in (sim_files, launched_sim_params):
        with pytest.raises(pytest.skip.Exception, match=stack.SIM[0]):
            step()


def test_the_package_declares_the_simulator_its_tests_read():
    root = ET.parse(PACKAGE_ROOT / 'package.xml').getroot()
    assert stack.SIM[0] in {e.text for e in root.iter('exec_depend')}


@pytest.mark.parametrize('name', ['stack.yaml', 'sim.yaml'])
def test_shipped_files_use_no_old_docking_name(name):
    assert check.old_docking_names(str(example() / name)) == []


@pytest.mark.parametrize('name', ['stack.yaml', 'sim.yaml'])
def test_shipped_files_set_no_tag_frame_or_ids(name):
    # A site's tags.json names each tag's id and frame; no node takes them from a file.
    assert check.retired_tag_keys(str(example() / name)) == []


@pytest.mark.parametrize(
    'values',
    [
        {'tag': {'frame': 'dock_tag'}},
        {'tag': {'frames': ['dock_tag']}},
        {'ids': [7]},
        {'tag': {'ids': [7]}},
    ],
)
def test_the_tag_check_finds_a_file_that_sets_them(tmp_path, values):
    product = tmp_path / 'stack.yaml'
    product.write_text(yaml.safe_dump({stack.DOCKING_NODE: {'ros__parameters': values}}))
    assert len(check.retired_tag_keys(str(product))) == 1


def test_the_example_docks_on_the_simulator():
    assert check.sim_docking(str(example() / 'bringup.yaml'))


def test_simulator_docking_has_its_charging_confirmation():
    # dharma_sim's file sets it
    assert check.sim_docking_problems(str(example() / 'bringup.yaml'), sim_files()) == []


def test_the_docking_check_finds_a_simulator_without_the_confirmation(tmp_path):
    bringup_file = tmp_path / 'bringup.yaml'
    bringup_file.write_text('docking: true\n')
    stack_file = tmp_path / 'stack.yaml'
    section = {'ros__parameters': {'charge': {'confirm_timeout_sec': 0.0}}}
    stack_file.write_text(yaml.safe_dump({stack.DOCKING_NODE: section}))
    assert check.sim_docking_problems(str(bringup_file), [str(stack_file)]) != []


def test_the_example_leaves_the_simulator_parameters_to_dharma_sim():
    # dharma_sim's config/stack.yaml describes the simulated robot; sim.yaml is for the robot.
    assert bringup.load_params(str(example() / 'sim.yaml')) == {}


@pytest.mark.parametrize(
    ('text', 'docks'),
    [
        ('fiducials_detector: aruco\n', stack.Options().docking),  # dharma_bringup's default
        ('docking: false\n', False),  # the top-level key reaches the simulator too
        ('docking: false\nsim:\n  docking: true\n', True),  # the sim block wins
        ('sim:\n  docking: false\n', False),
    ],
)
def test_the_simulator_docks_as_the_launch_resolves_it(tmp_path, text, docks):
    product = tmp_path / 'bringup.yaml'
    product.write_text(text)
    assert check.sim_docking(str(product)) is docks


def test_the_shipped_files_configure_only_known_nodes():
    data = bringup.merge_files(sim_files())
    assert bringup.unknown_sections(data, stack.known_sections()) == []


def with_lidar(robot_file: Path, tmp_path: Path) -> Path:
    """Return robot_file with its LiDAR placeholders filled (test_example_vendor.py: named)."""
    data = yaml.safe_load(robot_file.read_text())
    robot = data['/**']['ros__parameters']['robot']
    for lidar in robot.get('sensors', {}).get('lidar', {}).values():
        lidar['topic'] = lidar.get('topic') or '/points'
        lidar['frame'] = lidar.get('frame') or 'lidar'
    out = tmp_path / 'with_lidar.yaml'
    out.write_text(yaml.safe_dump(data))
    return out


def measured(tmp_path: Path) -> Path:
    """Return the example's robot file, its LiDAR named and every measured field written in."""
    data = yaml.safe_load(with_lidar(example() / 'robot.yaml', tmp_path).read_text())
    robot = data['/**']['ros__parameters']['robot']
    for name in MEASURED:
        *parents, leaf = name.split('.')
        node = robot
        for key in parents:
            node = node.setdefault(key, {})
        node[leaf] = 0.3
    out = tmp_path / 'robot.yaml'
    out.write_text(yaml.safe_dump(data))
    return out


def test_the_robot_launch_names_every_field_the_example_leaves_unset(tmp_path):
    # unmeasured: the launch stops and names each field; the check counts them as pending
    for robot_file in (example() / 'robot.yaml', with_lidar(example() / 'robot.yaml', tmp_path)):
        problems, pending = check.robot_file_check(str(robot_file))
        assert problems == []
        assert pending
    unset = check.robot_file_check(str(with_lidar(example() / 'robot.yaml', tmp_path)))[1]
    assert unset == [f'robot.{name}' for name in MEASURED]


def test_a_measured_robot_file_passes_the_robot_file_check(tmp_path):
    # a robot's measured robot.yaml keeps its CI green; the example's odometry is still pending
    problems, pending = check.robot_file_check(str(measured(tmp_path)))
    assert problems == []
    assert pending == [f'robot.odometry.{n}' for n in ('world_frame', 'body_frame', 'rate_hz')]


def test_a_robot_file_the_launch_rejects_is_a_problem(tmp_path):
    data = yaml.safe_load(measured(tmp_path).read_text())
    data['/**']['ros__parameters']['robot']['kinematics'] = 'hover'
    broken = tmp_path / 'broken.yaml'
    broken.write_text(yaml.safe_dump(data))
    problems, _ = check.robot_file_check(str(broken))
    assert problems and 'kinematics' in problems[0]


def test_the_example_folder_passes_the_folder_check():
    assert check.check_folder(str(example()), allowed=RESTATED_ON_PURPOSE) == []
    strict = check.check_folder(str(example()), strict=True)
    assert strict and all('is not set' in p for p in strict)  # pending until measured


def test_the_folder_check_names_a_typo_and_a_missing_robot_file(tmp_path):
    shutil.copytree(example(), tmp_path / 'robot')
    (tmp_path / 'robot' / 'stack.yaml').write_text('/**/no_such_node:\n  ros__parameters: {}\n')
    assert any('no_such_node' in p for p in check.check_folder(str(tmp_path / 'robot')))
    (tmp_path / 'robot' / 'robot.yaml').unlink()
    assert any('no robot.yaml' in p for p in check.check_folder(str(tmp_path / 'robot')))
    assert check.check_folder(str(tmp_path / 'nothing')) == [f'{tmp_path}/nothing: not a folder']


def test_the_folder_check_reads_bringup_yaml_as_the_launch(tmp_path):
    shutil.copytree(example(), tmp_path / 'robot')
    (tmp_path / 'robot' / 'bringup.yaml').write_text('no_such_argument: 1\n')
    assert any('no_such_argument' in p for p in check.check_folder(str(tmp_path / 'robot')))


@pytest.mark.skipif(shutil.which('ros2') is None, reason='ros2 CLI not available')
def test_show_args_smoke():
    """ros2 launch --show-args, when the package is installed (colcon test)."""
    try:
        from ament_index_python.packages import get_package_share_directory

        get_package_share_directory('dharma_bringup')
    except LookupError:
        pytest.skip('dharma_bringup is not installed')
    for name in ('robot.launch.py', 'sim.launch.py'):
        result = subprocess.run(
            ['ros2', 'launch', 'dharma_bringup', name, '--show-args'],
            capture_output=True,
            text=True,
            timeout=60,
            env={**os.environ, 'ROS_LOG_DIR': '/tmp'},
            check=False,
        )
        assert result.returncode == 0, result.stderr
        assert 'docking' in result.stdout
        assert "'config'" in result.stdout and 'DHARMA_ROBOT_CONFIG' in result.stdout


def test_the_example_is_where_the_tests_look():
    assert EXAMPLE.parent.name == 'robots'
