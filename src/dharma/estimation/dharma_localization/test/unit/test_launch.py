"""localization.launch.py: arguments go through dharma_utils.ros.launch."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

pytest.importorskip('launch')
pytest.importorskip('launch_ros')

from launch import LaunchContext

ROOT = Path(__file__).resolve().parents[2]
PATH = ROOT / 'launch' / 'localization.launch.py'
ARGS = {
    'params_file': '',
    'robot_params': '',
    'use_sim_time': '',
    'log_level': 'info',
    'tags_file': '',
    'sites_dir': '',
}


@pytest.fixture
def launch(monkeypatch):
    """The launch file as a module, reading config/ from the source tree, nodes as kwargs."""
    spec = importlib.util.spec_from_file_location('localization_launch', PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: str(ROOT))
    monkeypatch.setattr(module.dl, 'node', lambda **kwargs: kwargs)
    # the defaults path as it is; the Foxy copy of it is tested in test/ros/test_launch_params.py
    monkeypatch.setattr(module.dl, 'WILDCARD_SECTIONS', True)
    return module


def node_parameters(launch, **values) -> list:
    """Return the parameters entry the launch file gives the node for the launch arguments."""
    context = LaunchContext()
    context.launch_configurations.update({**ARGS, **values})
    (kwargs,) = launch.launch_node(context)
    return kwargs['parameters']


def overrides(parameters: list) -> dict:
    """Return the launch arguments that override the files (the trailing dict, if any)."""
    return parameters[-1] if isinstance(parameters[-1], dict) else {}


def test_empty_arguments_do_not_override(launch):
    parameters = node_parameters(launch, sites_dir='  ')
    assert parameters == [str(ROOT / 'config' / 'localization.yaml')]


def test_set_arguments_override_after_the_files(launch, tmp_path):
    robot, site = tmp_path / 'robot.yaml', tmp_path / 'site.yaml'
    robot.write_text('{}\n')
    site.write_text('{}\n')
    parameters = node_parameters(
        launch, robot_params=str(robot), params_file=str(site), tags_file=' a/tags.json '
    )
    assert parameters[:3] == [str(ROOT / 'config' / 'localization.yaml'), str(robot), str(site)]
    assert overrides(parameters) == {'tags_file': 'a/tags.json'}


@pytest.mark.parametrize('word', ['true', '1', 'yes', 'on', 'True'])
def test_every_true_word_turns_sim_time_on(launch, word):
    assert overrides(node_parameters(launch, use_sim_time=word)) == {'use_sim_time': True}


def test_a_word_that_is_not_a_boolean_raises(launch):
    with pytest.raises(ValueError, match='use_sim_time'):
        node_parameters(launch, use_sim_time='maybe')


def test_a_missing_parameter_file_raises(launch, tmp_path):
    with pytest.raises(FileNotFoundError):
        node_parameters(launch, params_file=str(tmp_path / 'missing.yaml'))


def test_arguments_of_the_contract(launch):
    names = {a.name for a in launch.generate_launch_description().get_launch_arguments()}
    assert {'params_file', 'robot_params', 'use_sim_time', 'log_level'} <= names
