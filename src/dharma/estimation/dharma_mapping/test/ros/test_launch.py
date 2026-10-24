"""#10: empty launch arguments never override a value from a params file."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

LAUNCH = Path(__file__).resolve().parents[2] / 'launch' / 'mapping.launch.py'


@pytest.fixture(scope='module')
def launch():
    pytest.importorskip('launch_ros')
    spec = importlib.util.spec_from_file_location('mapping_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_empty_arguments_add_no_overrides(launch, tmp_path):
    params = tmp_path / 'site.yaml'
    params.write_text('site_manager_node:\n  ros__parameters:\n    site: lobby\n')
    empty = {'sites_dir': '', 'site': '', 'start_mapping': '', 'use_sim_time': ''}
    for node in launch.NODES:
        assert launch.compose('default.yaml', ['', str(params)], empty, node) == [
            'default.yaml',
            str(params),
        ]


def test_set_arguments_override_their_nodes_only(launch):
    values = {'sites_dir': '/data/sites', 'site': 'hall', 'start_mapping': 'true'}
    manager = launch.compose('d.yaml', [], values, 'site_manager_node')
    assert manager[-1] == {'sites_dir': '/data/sites', 'site': 'hall', 'start_mapping': True}
    mapper = launch.compose('d.yaml', [], {**values, 'use_sim_time': 'true'}, 'grid_mapper_node')
    assert mapper[-1] == {'sites_dir': '/data/sites', 'use_sim_time': True}


def test_missing_params_file_fails_the_launch(launch, tmp_path):
    with pytest.raises(FileNotFoundError):
        launch.compose('d.yaml', [str(tmp_path / 'typo.yaml')], {}, 'grid_mapper_node')
