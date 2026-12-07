"""The template's robot file names no vendor: robot.launch.py needs nothing of src/external."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from dharma_bringup import bringup, stack
from dharma_utils.robot import MEASURED

ROOT = Path(__file__).resolve().parents[2]
PACKAGE = ROOT.name
ROBOT_FILE = ROOT / 'config' / 'robot.yaml'
VENDOR = ('fast_lio', 'livox_ros_driver2')  # the packages of external.repos
template_only = pytest.mark.skipif(PACKAGE != 'robot_bringup', reason='the template only')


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


def resolve(monkeypatch, robot_params: str):
    """Return the Options of robot.launch.py on robot_params, in a workspace without VENDOR."""
    from dharma_bringup import launch_utils

    installed = launch_utils.share

    def share(package, *parts):
        if package in VENDOR:
            raise bringup.BringupError(f'package {package!r} is not built in this workspace')
        return str(ROOT.joinpath(*parts)) if package == PACKAGE else installed(package, *parts)

    monkeypatch.setattr(launch_utils, 'share', share)
    defaults = {name: default for name, (_, default, _) in launch_utils.ARGUMENTS.items()}
    arg = {**defaults, 'robot_params': robot_params, 'health': 'false'}.__getitem__
    return launch_utils.resolve(arg, PACKAGE, sim=False)[0]


@template_only
def test_the_template_names_no_vendor_and_starts_no_estimator():
    values = robot()
    lidar = values['sensors']['lidar']['main']
    assert values['odometry']['method'] == 'external'
    assert lidar['type'] == 'pointcloud2'
    assert [lidar['topic'], lidar['frame']] == ['', '']  # placeholders the product fills
    flat = bringup.flatten(values)
    named = [k for k, v in flat.items() if any(w in str(v).lower() for w in ('livox', 'lio'))]
    assert named == []  # the comments may name the opt-in Livox and FAST-LIO, no value does


@template_only
def test_the_template_names_the_lidar_placeholders_it_leaves_empty(monkeypatch, tmp_path):
    with pytest.raises(bringup.BringupError) as error:
        resolve(monkeypatch, robot_file(tmp_path, {}))
    assert 'lidar.main' in str(error.value)
    assert 'topic' in str(error.value) and 'frame' in str(error.value)


@template_only
def test_the_filled_template_launches_without_the_external_packages(monkeypatch, tmp_path):
    filled = {
        'sensors.lidar.main.topic': '/points',
        'sensors.lidar.main.frame': 'lidar',
        'odometry.topic': '/odom_estimate',
        'odometry.world_frame': 'odom_estimate',
        'odometry.body_frame': 'body_estimate',
    }
    options = resolve(monkeypatch, robot_file(tmp_path, filled))
    assert options.odometry == 'external'
    estimators = {n for nodes in stack.ESTIMATOR_NODES.values() for n in nodes}
    assert sorted(estimators & set(stack.node_names(options))) == []
