"""The template's robot file names no vendor: robot.launch.py needs nothing of src/external."""

from __future__ import annotations

from pathlib import Path
import re

import pytest
import yaml

from dharma_bringup import bringup, stack
from dharma_utils.config import dotted
from dharma_utils.robot import MEASURED

ROOT = Path(__file__).resolve().parents[2]
PACKAGE = ROOT.name
ROBOT_FILE = ROOT / 'config' / 'robot.yaml'
VENDOR = ('fast_lio', 'livox_ros_driver2')  # the packages of external.repos
OUTER = ('/**', 'ros__parameters', 'robot')  # the keys above the robot block
FILLED = {
    'topic': '/points',
    'frame': 'lidar',
    'rate_hz': 10.0,
    'world_frame': 'odom_est',
    'body_frame': 'body',
}
# init_project.py renames robot_bringup and leaves the hub-only script out of a product
TEMPLATE = (ROOT.parents[1] / 'scripts' / 'init_project.py').is_file()
template_only = pytest.mark.skipif(not TEMPLATE, reason='the template only')


def robot() -> dict:
    """Return the robot block of the template's robot file."""
    return yaml.safe_load(ROBOT_FILE.read_text())['/**']['ros__parameters']['robot']


def put(block: dict, name: str, value) -> None:
    """Set the dotted name in the nested block."""
    *parents, leaf = name.split('.')
    for key in parents:
        block = block.setdefault(key, {})
    block[leaf] = value


def robot_file(tmp_path: Path, values: dict) -> str:
    """Return the template's robot file, measured, with values (dotted names) written in."""
    block = robot()
    for name in MEASURED:
        put(block, name, 0.3)
    for name, value in values.items():
        put(block, name, value)
    out = tmp_path / 'robot.yaml'
    out.write_text(yaml.safe_dump({'/**': {'ros__parameters': {'robot': block}}}))
    return str(out)


def required() -> list[str]:
    """Return the dotted names the template's robot file marks '# required' (empty values)."""
    names, parents = [], []
    for line in ROBOT_FILE.read_text().splitlines():
        match = re.match(r'^( *)(\w+):(.*)$', line)
        if not match:
            continue
        indent, key, rest = len(match[1]), match[2], match[3]
        parents = [(i, k) for i, k in parents if i < indent]
        if '# required' in rest:
            names.append('.'.join([k for _, k in parents if k not in OUTER] + [key]))
        parents.append((indent, key))
    return names


def launch(monkeypatch, robot_params: str) -> tuple[stack.Options, list[str]]:
    """Run robot.launch.py on robot_params without VENDOR; return Options, packages looked up."""
    from launch import LaunchContext

    from dharma_bringup import launch as bringup_launch
    from dharma_bringup import launch_utils

    installed, resolve_ = launch_utils.share, launch_utils.resolve
    looked_up, resolved = [], []

    def share(package, *parts):
        looked_up.append(package)
        if package in VENDOR:
            raise bringup.BringupError(f'package {package!r} is not built in this workspace')
        return str(ROOT.joinpath(*parts)) if package == PACKAGE else installed(package, *parts)

    def spy(*args, **kwargs):
        result = resolve_(*args, **kwargs)
        resolved.append(result[0])
        return result

    monkeypatch.setattr(launch_utils, 'share', share)
    monkeypatch.setattr(launch_utils, 'resolve', spy)
    for variable in launch_utils.ENVIRONMENT.values():
        monkeypatch.delenv(variable, raising=False)
    context = LaunchContext()
    context.launch_configurations.update({'robot_params': robot_params, 'health': 'false'})
    for entity in bringup_launch.robot(PACKAGE).entities:  # the arguments, then the setup
        entity.visit(context)
    return resolved[0], looked_up


@template_only
def test_the_template_names_no_vendor_and_starts_no_estimator():
    values = robot()
    lidar = values['sensors']['lidar']['main']
    assert values['odometry']['method'] == 'external'
    assert lidar['type'] == 'pointcloud2'
    assert [lidar['topic'], lidar['frame']] == ['', '']  # placeholders the product fills
    flat = dotted(values)
    named = [k for k, v in flat.items() if any(w in str(v).lower() for w in ('livox', 'lio'))]
    assert named == []  # the comments may name the opt-in Livox and FAST-LIO, no value does


@template_only
def test_the_template_names_the_lidar_placeholders_it_leaves_empty(monkeypatch, tmp_path):
    with pytest.raises(bringup.BringupError) as error:
        launch(monkeypatch, robot_file(tmp_path, {}))
    assert 'lidar.main' in str(error.value)
    assert 'topic' in str(error.value) and 'frame' in str(error.value)


@template_only
@pytest.mark.parametrize('name', required())
def test_a_field_the_template_marks_required_stops_the_launch_when_empty(
    monkeypatch, tmp_path, name
):
    others = {n: FILLED[n.rsplit('.', 1)[1]] for n in required() if n != name}
    with pytest.raises(bringup.BringupError) as error:
        launch(monkeypatch, robot_file(tmp_path, others))
    assert name.rsplit('.', 1)[1] in str(error.value)


@template_only
def test_the_template_names_the_odometry_fields_robot_launch_requires():
    assert set(required()) >= {
        'odometry.rate_hz',
        'odometry.world_frame',
        'odometry.body_frame',
    }
    assert 'odometry.topic' not in required()  # empty: the driver's odom_topic
    assert robot()['odometry']['watch'] is True  # the opt-out is explicit, never the default


@template_only
def test_the_template_with_only_the_lidar_stops_at_the_unwatched_odometry(monkeypatch, tmp_path):
    lidar = {'sensors.lidar.main.topic': '/points', 'sensors.lidar.main.frame': 'lidar'}
    with pytest.raises(bringup.BringupError) as error:
        launch(monkeypatch, robot_file(tmp_path, lidar))
    text = str(error.value)
    assert 'robot.odometry.world_frame, body_frame, rate_hz' in text
    assert 'robot.odometry.watch: false' in text


@template_only
def test_the_template_runs_unwatched_only_when_the_robot_file_says_so(monkeypatch, tmp_path):
    values = {
        'sensors.lidar.main.topic': '/points',
        'sensors.lidar.main.frame': 'lidar',
        'odometry.watch': False,
    }
    options, _ = launch(monkeypatch, robot_file(tmp_path, values))
    assert options.odometry == 'external'


@template_only
def test_the_filled_template_launches_without_the_external_packages(monkeypatch, tmp_path):
    filled = {
        'sensors.lidar.main.topic': '/points',
        'sensors.lidar.main.frame': 'lidar',
        'odometry.topic': '/odom_estimate',
        'odometry.rate_hz': 20.0,
        'odometry.world_frame': 'odom_estimate',
        'odometry.body_frame': 'body_estimate',
    }
    options, looked_up = launch(monkeypatch, robot_file(tmp_path, filled))
    assert options.odometry == 'external'
    assert sorted(set(VENDOR) & set(looked_up)) == []  # no include or file of src/external
    started = {n.rsplit('/', 1)[-1] for n in stack.node_names(options)}  # without namespace
    estimators = {n for nodes in stack.estimator_nodes().values() for n in nodes}
    fiducials = {n for nodes in stack.FIDUCIAL_NODES.values() for n in nodes}
    assert sorted(estimators & started) == []
    assert sorted(fiducials & started) == []  # no camera or tag detector by default
