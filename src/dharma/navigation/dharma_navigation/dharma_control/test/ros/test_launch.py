"""Launch file: set arguments win over the package defaults on every distro (Foxy too)."""

from __future__ import annotations

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.substitutions import TextSubstitution
from launch_ros.actions import Node
import pytest
import rclpy
import yaml

from dharma_utils.ros import compat

ROOT = Path(__file__).resolve().parents[2]
NODE = 'control_mux_node'


def load_launch():
    """Import launch/control.launch.py as a module."""
    spec = importlib.util.spec_from_file_location(
        'control_launch', ROOT / 'launch' / 'control.launch.py'
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def share_with_defaults(tmp_path: Path, extra: dict) -> str:
    """Return a share directory whose defaults are the package's plus extra."""
    defaults = yaml.safe_load((ROOT / 'config' / 'control_params.yaml').read_text())
    defaults[NODE]['ros__parameters'].update(extra)
    config = tmp_path / 'share' / 'config'
    config.mkdir(parents=True)
    (config / 'control_params.yaml').write_text(yaml.safe_dump(defaults))
    return str(config.parent)


def launched(launch, arguments: dict) -> list:
    """Run the launch file's node setup; return the --params-file paths of the mux."""
    context = LaunchContext()
    for argument in launch.generate_launch_description().get_launch_arguments():
        value = arguments.get(argument.name, argument.default_value[0].text)
        context.launch_configurations[argument.name] = value
    (action,) = [a for a in launch._nodes(context) if isinstance(a, Node)]
    action._perform_substitutions(context)  # writes the dicts as launch_ros does
    texts = [s.text for part in action.cmd for s in part if isinstance(s, TextSubstitution)]
    return [texts[i + 1] for i, t in enumerate(texts) if t == '--params-file']


def effective(files: list, names: tuple) -> dict:
    """Return the values rcl gives the mux started with these parameter files."""
    args = ['--ros-args'] + [x for f in files for x in ('--params-file', f)]
    compat.init()
    try:
        probe = rclpy.create_node(
            NODE, cli_args=args, automatically_declare_parameters_from_overrides=True
        )
        values = {n: probe.get_parameter(n).value for n in names}
        probe.destroy_node()
        return values
    finally:
        compat.try_shutdown()


def test_the_launch_file_parses_no_boolean_itself():
    """T6: dharma_utils.ros.launch reads the booleans and assembles the parameters."""
    launch = load_launch()
    assert not hasattr(launch, 'overrides') and not hasattr(launch, 'parameters')
    assert "'true'" not in (ROOT / 'launch' / 'control.launch.py').read_text()


def test_on_means_true_and_a_word_that_is_not_a_boolean_stops_the_launch(tmp_path, monkeypatch):
    launch = load_launch()
    share = share_with_defaults(tmp_path, {'use_sim_time': False})
    monkeypatch.setattr(launch, 'get_package_share_directory', lambda package: share)
    assert effective(launched(launch, {'use_sim_time': 'on'}), ('use_sim_time',)) == {
        'use_sim_time': True
    }
    with pytest.raises(ValueError, match='use_sim_time'):
        launched(launch, {'use_sim_time': 'maybe'})


def test_a_missing_parameter_file_stops_the_launch(tmp_path):
    with pytest.raises(FileNotFoundError, match=r'nope\.yaml'):
        launched(load_launch(), {'robot_params': str(tmp_path / 'nope.yaml')})


def test_set_argument_wins_over_the_defaults_file(tmp_path, monkeypatch):
    """use_sim_time:=true beats use_sim_time: false in the mux section of the defaults."""
    launch = load_launch()
    share = share_with_defaults(tmp_path, {'use_sim_time': False})
    monkeypatch.setattr(launch, 'get_package_share_directory', lambda package: share)
    values = effective(launched(launch, {'use_sim_time': 'true'}), ('use_sim_time', 'mode'))
    assert values == {'use_sim_time': True, 'mode': 'auto'}  # the rest of the defaults stays


def test_empty_argument_keeps_the_files(tmp_path, monkeypatch):
    """No use_sim_time:= leaves the defaults; a params_file section beats the defaults."""
    launch = load_launch()
    share = share_with_defaults(tmp_path, {'use_sim_time': True})
    params = tmp_path / 'params.yaml'
    params.write_text(yaml.safe_dump({NODE: {'ros__parameters': {'mode': 'remote'}}}))
    monkeypatch.setattr(launch, 'get_package_share_directory', lambda package: share)
    values = effective(launched(launch, {'params_file': str(params)}), ('use_sim_time', 'mode'))
    assert values == {'use_sim_time': True, 'mode': 'remote'}


def test_arguments_of_the_launch_contract():
    """params_file, robot_params, use_sim_time and log_level, like every Dharma package."""
    names = {a.name for a in load_launch().generate_launch_description().get_launch_arguments()}
    assert {'params_file', 'robot_params', 'use_sim_time', 'log_level', 'cmd_vel_topic'} <= names
