"""Review #10: an empty launch argument never overrides a params file."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

pytest.importorskip('launch')
pytest.importorskip('launch_ros')

PATH = Path(__file__).resolve().parents[2] / 'launch' / 'localization.launch.py'


def load():
    spec = importlib.util.spec_from_file_location('localization_launch', PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_empty_arguments_do_not_override():
    launch = load()
    assert launch.overrides({'tags_file': '', 'sites_dir': '  '}) == []
    assert launch.overrides({'tags_file': ' a/tags.json ', 'sites_dir': ''}) == [
        {'tags_file': 'a/tags.json'}
    ]
    assert launch.overrides({'use_sim_time': False}) == [{'use_sim_time': False}]


def test_parameter_files_in_order_and_only_when_set():
    launch = load()
    assert launch.parameter_files('defaults.yaml', '', ' ') == ['defaults.yaml']
    assert launch.parameter_files('d.yaml', 'robot.yaml', 'site.yaml') == [
        'd.yaml',
        'robot.yaml',
        'site.yaml',
    ]


def test_arguments_of_the_contract():
    names = {a.name for a in load().generate_launch_description().get_launch_arguments()}
    assert {'params_file', 'robot_params', 'use_sim_time', 'log_level'} <= names
