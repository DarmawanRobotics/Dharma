"""The template against the built stack: thin launch files, node names, the shipped files."""

from __future__ import annotations

from dataclasses import replace
from importlib.metadata import entry_points
import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml

from dharma_bringup import bringup, launch, stack, testing, wiring
from dharma_bringup.params import node_sections
from dharma_utils.robot import MEASURED

ROOT = Path(__file__).resolve().parents[2]
PACKAGE = ROOT.name  # the product package: robot_bringup until init_project.py renames it
# init_project.py renames robot_bringup and leaves the hub-only script out of a product
TEMPLATE = (ROOT.parents[1] / 'scripts' / 'init_project.py').is_file()
CONFIG = ROOT / 'config'
# Shipped overrides that restate a package default on purpose (file, 'node:parameter').
RESTATED_ON_PURPOSE: set[tuple[str, str]] = set()


def load_launch(name: str):
    """Import launch/<name> as a module."""
    module_name = name.split('.', maxsplit=1)[0]
    spec = importlib.util.spec_from_file_location(module_name, ROOT / 'launch' / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def argument_names(description) -> list[str]:
    """Return the launch argument names a launch description declares, in order."""
    return [a.name for a in description.get_launch_arguments()]


def console_entries() -> list[dict]:
    """Return the nodes() dictionary of every dharma.console entry point of the built stack."""
    found = entry_points()
    group = (
        found.select(group='dharma.console')
        if hasattr(found, 'select')
        else found.get('dharma.console', [])
    )
    return [point.load()() for point in group]


def console_nodes() -> dict[str, list[str]]:
    """Return package -> node names of every dharma.console entry point of the built stack."""
    out = {}
    for info in console_entries():
        out.setdefault(info['package'], []).extend(n['node'] for n in info['nodes'])
    return out


def sim_stack_file() -> str:
    """Return dharma_sim's config/stack.yaml; skip the test when it is not installed."""
    from ament_index_python import packages

    try:
        share = Path(packages.get_package_share_directory(stack.SIM[0]))
    except LookupError:  # a robot-only workspace: the simulator checks do not apply
        pytest.skip(f'{stack.SIM[0]} is not installed: the simulator checks need it')
    found = share / 'config' / 'stack.yaml'
    if not found.is_file():
        pytest.skip(f'{stack.SIM[0]} ships no config/stack.yaml: build a newer {stack.SIM[0]}')
    return str(found)


def sim_files() -> list[str]:
    """Return the stack files of sim.launch.py, in order: the product's, dharma_sim's, sim.yaml."""
    return [str(CONFIG / 'stack.yaml'), sim_stack_file(), str(CONFIG / 'sim.yaml')]


def launched_sim_params(monkeypatch) -> dict:
    """Return node -> section: what sim.launch.py merges, as dharma_bringup resolves it."""
    from dharma_bringup import launch_utils

    sim_stack_file()  # skip, not fail, where dharma_sim or its stack file is missing
    installed = launch_utils.share

    def share(package, *parts):
        return str(ROOT.joinpath(*parts)) if package == PACKAGE else installed(package, *parts)

    monkeypatch.setattr(launch_utils, 'share', share)  # this checkout, installed or not
    defaults = {name: default for name, (_, default, _) in launch_utils.ARGUMENTS.items()}
    arg = {**defaults, 'robot_params': '', 'health': 'false'}.__getitem__  # health adds lists
    options, _, _ = launch_utils.resolve(arg, PACKAGE, sim=True)
    return node_sections(bringup.load_params(options.params_file))


def test_sim_files_are_the_files_the_simulator_launch_merges(monkeypatch):
    # The checks below read sim_files(): this pins it to what dharma_bringup really merges.
    assert launched_sim_params(monkeypatch) == bringup.merge_files(sim_files())


def package_defaults(below=()) -> dict:
    """Return node -> {parameter: Entry}: the package defaults, then the files below (in order)."""
    from ament_index_python.packages import get_package_share_directory

    defaults = {}
    under = [bringup.load_params(str(path)) for path in below]
    for info in console_entries():
        root = Path(get_package_share_directory(info['package']))
        files = [bringup.load_params(str(root / name)) for name in info['defaults']]
        defaults.update(testing.package_defaults(info, files + under))
    return defaults


@pytest.mark.parametrize(
    ('name', 'build'), [('robot.launch.py', launch.robot), ('sim.launch.py', launch.sim)]
)
def test_the_launch_files_are_the_thin_ones_of_dharma_bringup(name, build):
    module = load_launch(name)
    expected = argument_names(build(PACKAGE))
    assert argument_names(module.generate_launch_description()) == expected
    assert 'docking' in expected
    assert f'from {PACKAGE}' not in (ROOT / 'launch' / name).read_text()


def test_the_package_has_no_composition_of_its_own():
    assert not list((ROOT / PACKAGE).glob('*.py'))
    assert not list((ROOT / 'test').rglob('test_stack.py'))


def test_composition_node_names_match_the_packages():
    nodes = console_nodes()
    if not nodes:
        pytest.skip('no dharma.console entry point: the stack is not built')
    for name, (package, _, started) in stack.COMPONENTS.items():
        missing = sorted(set(started) - set(nodes.get(package, ())))
        assert not missing, f'{name}: {package} starts no node {missing}'
    every = {n for names in nodes.values() for n in names}
    assert sorted(set(stack.known_sections()) - every) == []


def check_overrides(name: str, below: int) -> None:
    """Fail when config/<name> restates a default of the files below it (the first below)."""
    if not console_entries():
        pytest.skip('no dharma.console entry point: the stack is not built')
    below_files = sim_files()[:below] if below else []  # the robot side needs no dharma_sim
    defaults = package_defaults(below_files)  # sim.yaml comes after dharma_sim's file
    if not defaults:
        pytest.skip('no dharma.console entry point: the stack is not built')
    allowed = {entry for file, entry in RESTATED_ON_PURPOSE if file == name}
    overrides = bringup.load_params(str(CONFIG / name))
    assert testing.restated(overrides, defaults, allowed) == []
    # An allowed entry that no longer restates its default is stale: drop it from the list.
    assert sorted(allowed - set(testing.restated(overrides, defaults))) == []


@pytest.mark.parametrize(('name', 'below'), [('stack.yaml', 0), ('sim.yaml', 2)])
def test_shipped_overrides_differ_from_the_defaults(name, below):
    check_overrides(name, below)


def hide_package(monkeypatch, package: str) -> None:
    """Make the ament index and the console entry points answer that package is not installed."""
    from ament_index_python import packages

    original = packages.get_package_share_directory
    entries = [info for info in console_entries() if info['package'] != package]
    monkeypatch.setitem(globals(), 'console_entries', lambda: entries)

    def share(name, *args, **kwargs):
        if name == package:
            raise packages.PackageNotFoundError(name)
        return original(name, *args, **kwargs)

    monkeypatch.setattr(packages, 'get_package_share_directory', share)


def test_without_dharma_sim_the_robot_checks_run_and_the_simulator_checks_skip(monkeypatch):
    hide_package(monkeypatch, stack.SIM[0])  # a robot-only workspace, the M20 computer for one
    check_overrides('stack.yaml', 0)  # the robot side reads no simulator file
    for check in (sim_files, lambda: launched_sim_params(monkeypatch)):
        with pytest.raises(pytest.skip.Exception, match=stack.SIM[0]):
            check()


def test_a_dharma_sim_without_its_stack_file_skips_the_simulator_checks(monkeypatch, tmp_path):
    from ament_index_python import packages

    monkeypatch.setattr(packages, 'get_package_share_directory', lambda name: str(tmp_path))
    with pytest.raises(pytest.skip.Exception, match=r'config/stack\.yaml'):
        sim_files()  # an older dharma_sim: its share has no config/stack.yaml


def test_the_package_declares_the_simulator_its_tests_read():
    root = ET.parse(ROOT / 'package.xml').getroot()
    assert stack.SIM[0] in {e.text for e in root.iter('test_depend')}


@pytest.mark.parametrize('name', ['stack.yaml', 'sim.yaml'])
def test_shipped_files_use_no_old_docking_name(name):
    from dharma_navigation.core.config.docking import RENAMED

    section = bringup.load_params(str(CONFIG / name)).get(stack.DOCKING_NODE, {})
    params = bringup.flatten(section.get('ros__parameters', {}))
    assert sorted(set(params) & set(RENAMED)) == []


def retired_tag_keys(file: Path) -> list[str]:
    """Return 'node: parameter' for every tag.frame, tag.frames or ids the file sets."""
    found = []
    for node, section in bringup.load_params(str(file)).items():
        for name in bringup.flatten(section.get('ros__parameters', {})):
            if any(f'.{name}'.endswith(f'.{key}') for key in ('tag.frame', 'tag.frames', 'ids')):
                found.append(f'{node}: {name}')
    return found


@pytest.mark.parametrize('name', ['stack.yaml', 'sim.yaml'])
def test_shipped_files_set_no_tag_frame_or_ids(name):
    # A site's tags.json names each tag's id and frame; no node takes them from a file.
    assert retired_tag_keys(CONFIG / name) == []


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
    assert len(retired_tag_keys(product)) == 1


def sim_docking(bringup_file: Path) -> bool:
    """Return whether sim.launch.py starts docking_node with bringup_file, as sim() resolves it."""
    try:
        from dharma_bringup.product import product_defaults
    except ImportError:  # dharma_bringup before product.py
        from dharma_bringup.bringup import product_defaults
    sim_own = {name: type(default) for name, (default, _) in launch.SIM_OWN.items()}
    shared, block = product_defaults(str(bringup_file), launch.SIM_ARGUMENTS, sim_own)
    value = {**shared, **block}.get('docking', stack.Options().docking)
    return bringup.truthy(value)


def check_sim_docking(bringup_file: Path, files: list[str]) -> None:
    """Fail when the simulator docks without a charging confirmation (files merged in order)."""
    if not sim_docking(bringup_file):
        return  # a product may leave docking off on the simulator
    section = bringup.merge_files(files)[stack.DOCKING_NODE]['ros__parameters']
    params = bringup.flatten(section)  # 'a.b' and 'a: {b}' are one parameter to rcl
    assert params['charge.confirm_timeout_sec'] > 0  # the simulated battery reports charging


@pytest.mark.skipif(not TEMPLATE, reason='the template only')
def test_the_template_docks_on_the_simulator():
    assert sim_docking(CONFIG / 'bringup.yaml')


def test_simulator_docking_has_its_charging_confirmation():
    check_sim_docking(CONFIG / 'bringup.yaml', sim_files())  # dharma_sim's file sets it


@pytest.mark.skipif(not TEMPLATE, reason='the template only')
def test_the_template_leaves_the_simulator_parameters_to_dharma_sim():
    # dharma_sim's config/stack.yaml describes the simulated robot; sim.yaml is for the product.
    assert bringup.load_params(str(CONFIG / 'sim.yaml')) == {}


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
    assert sim_docking(product) is docks


def test_the_shipped_files_configure_only_known_nodes():
    data = bringup.merge_files(sim_files())
    assert bringup.unknown_sections(data, stack.known_sections()) == []


def with_lidar(robot_file: str, tmp_path: Path) -> str:
    """Return robot_file with its LiDAR placeholders filled (test_template_vendor.py: named)."""
    data = yaml.safe_load(Path(robot_file).read_text())
    robot = data['/**']['ros__parameters']['robot']
    for lidar in robot.get('sensors', {}).get('lidar', {}).values():
        lidar['topic'] = lidar.get('topic') or '/points'
        lidar['frame'] = lidar.get('frame') or 'lidar'
    out = tmp_path / 'with_lidar.yaml'
    out.write_text(yaml.safe_dump(data))
    return str(out)


def check_robot_file(robot_file: str) -> None:
    """Fail unless the robot launch takes robot_file or names every field it does not set."""
    data = bringup.load_params(robot_file).get(bringup.WILDCARD, {})
    given = bringup.flatten(data.get('ros__parameters', {}))
    lidar = [
        key
        for key, value in given.items()
        if key.startswith('robot.sensors.lidar.')
        and key.endswith(('.topic', '.frame'))
        and not value
    ]
    if lidar:  # a product that has not named its LiDAR yet: the launch names the empty fields
        with pytest.raises(bringup.BringupError) as error:
            bringup.robot_profile(robot_file)
        assert [k for k in lidar if k not in str(error.value)] == [], 'names every empty field'
        return
    unset = [f'robot.{name}' for name in MEASURED if given.get(f'robot.{name}') is None]
    if not unset:
        check_odometry(bringup.robot_profile(robot_file))  # measured: the launch takes it
        return
    with pytest.raises(bringup.BringupError, match='measured') as error:
        bringup.robot_profile(robot_file)
    missing = [name for name in unset if name not in str(error.value)]
    assert missing == [], 'the error names every field that must be measured'


def check_odometry(profile) -> None:
    """Fail unless the robot launch watches the odometry or names every field it does not set."""
    method = bringup.odometry_methods()[profile.odometry.method or 'external']
    if method.preset:  # the preset writes what its estimator publishes
        return
    odometry = profile.odometry  # the method's publishes stand under the robot file (wire())
    given = {k: v for k, v in method.publishes.items() if not getattr(odometry, k)}
    profile = replace(profile, odometry=replace(odometry, **given))
    missing = wiring.unwatched_odometry(profile)
    if not missing or not profile.odometry.watch:  # watched, or the explicit opt-out
        wiring.check_watched(profile, method.name, method)
        return
    with pytest.raises(bringup.BringupError, match=r'robot\.odometry') as error:
        wiring.check_watched(profile, method.name, method)
    assert [n for n in missing if n not in str(error.value)] == [], 'names every empty field'


def test_the_robot_file_is_measured_or_the_robot_launch_names_what_is_missing(tmp_path):
    # the template: unmeasured, a product: measured; a product's own file is checked as it is
    robot_file = str(CONFIG / 'robot.yaml')
    check_robot_file(with_lidar(robot_file, tmp_path) if TEMPLATE else robot_file)


def test_a_measured_robot_file_passes_the_robot_file_check(tmp_path):
    data = yaml.safe_load(Path(with_lidar(str(CONFIG / 'robot.yaml'), tmp_path)).read_text())
    robot = data['/**']['ros__parameters']['robot']
    for name in MEASURED:
        *parents, leaf = name.split('.')
        node = robot
        for key in parents:
            node = node.setdefault(key, {})
        node[leaf] = 0.3
    measured = tmp_path / 'robot.yaml'
    measured.write_text(yaml.safe_dump(data))
    check_robot_file(str(measured))  # a product's measured robot.yaml keeps its CI green


@pytest.mark.skipif(shutil.which('ros2') is None, reason='ros2 CLI not available')
def test_show_args_smoke():
    """ros2 launch --show-args, when the package is installed (colcon test)."""
    try:
        from ament_index_python.packages import get_package_share_directory

        get_package_share_directory(PACKAGE)
    except LookupError:
        pytest.skip(f'{PACKAGE} is not installed')
    for name in ('robot.launch.py', 'sim.launch.py'):
        result = subprocess.run(
            ['ros2', 'launch', PACKAGE, name, '--show-args'],
            capture_output=True,
            text=True,
            timeout=60,
            env={**os.environ, 'ROS_LOG_DIR': '/tmp'},
            check=False,
        )
        assert result.returncode == 0, result.stderr
        assert 'docking' in result.stdout
