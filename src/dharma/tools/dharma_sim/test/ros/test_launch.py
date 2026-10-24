"""Launch file: parameter order, empty arguments never override, site drawing."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import rclpy
import yaml

from dharma_sim.utils.launch_params import node_overrides
from dharma_utils.io import SiteLayout, read_route, read_tags
from dharma_utils.ros import compat

ROOT = Path(__file__).resolve().parents[2]


def load_launch():
    """Import launch/sim.launch.py as a module."""
    spec = importlib.util.spec_from_file_location('sim_launch', ROOT / 'launch' / 'sim.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_parameter_files_and_overrides():
    """Defaults first, then the robot profile and params_file; only non-empty overrides."""
    launch = load_launch()
    assert launch.parameter_files('d.yaml', ' ', '') == ['d.yaml']
    assert launch.parameter_files('d.yaml', 'r.yaml', 'p.yaml') == ['d.yaml', 'r.yaml', 'p.yaml']
    assert launch.overrides({'world_file': '', 'robot_ns': ' '}) == {}
    assert launch.overrides({'world_file': 'w', 'use_sim_time': False}) == {
        'world_file': 'w',
        'use_sim_time': False,
    }
    assert node_overrides('sim_robot_node', {}) == []


def effective(parameters: list, node: str, names: tuple, tmp_path) -> dict:
    """Return the parameters rcl gives node for a launch `parameters` list (dicts as /**)."""
    args = ['--ros-args']
    for i, entry in enumerate(parameters):
        path = entry
        if isinstance(entry, dict):  # what launch_ros does with a dict
            path = tmp_path / f'dict_{i}.yaml'
            path.write_text(yaml.safe_dump({'/**': {'ros__parameters': entry}}))
        args += ['--params-file', str(path)]
    compat.init()
    try:
        probe = rclpy.create_node(
            node, cli_args=args, automatically_declare_parameters_from_overrides=True
        )
        values = {name: probe.get_parameter(name).value for name in names}
        probe.destroy_node()
        return values
    finally:
        compat.try_shutdown()


def test_set_arguments_win_over_the_defaults_file(tmp_path):
    """Foxy: a launch argument beats the node's entry of config/sim.yaml (rcl precedence)."""
    launch = load_launch()
    extra = launch.overrides({'scenario_file': 'drift', 'robot_ns': 'r2', 'world_file': ''})
    params = [str(ROOT / 'config' / 'sim.yaml'), *node_overrides('sim_robot_node', extra)]
    names = ('scenario_file', 'robot_ns', 'world_file')
    values = effective(params, 'sim_robot_node', names, tmp_path)
    assert values['scenario_file'] == 'drift' and values['robot_ns'] == 'r2'
    assert values['world_file'] == ''  # empty arguments never override


def test_arguments_of_the_launch_contract():
    """params_file, robot_params, use_sim_time and log_level, like every Dharma package."""
    names = {a.name for a in load_launch().generate_launch_description().get_launch_arguments()}
    assert {'params_file', 'robot_params', 'use_sim_time', 'log_level'} <= names
    assert {'world', 'scenario', 'site', 'sites_dir'} <= names


def test_draw_site_writes_map_tags_and_route(tmp_path):
    """site:= writes the world's map, its tags and its route (no POIs or tours)."""
    launch = load_launch()
    world = str(ROOT / 'config' / 'worlds' / 'mall_loop.yaml')
    assert launch.draw_site(world, str(tmp_path), 'mall')
    layout = SiteLayout(str(tmp_path), 'mall')
    assert Path(layout.map_yaml).is_file()
    assert 'base_map' in read_tags(layout.tags)[0]
    assert len(read_route(str(Path(layout.routes) / 'mall_loop.csv'))) > 100
    assert not launch.draw_site(world, str(tmp_path), 'mall')  # left alone the second time
