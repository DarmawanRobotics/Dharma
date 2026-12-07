"""Launch file: set arguments win over the package defaults on every distro (Foxy too)."""

from __future__ import annotations

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.substitutions import TextSubstitution
from launch_ros.actions import Node, PushRosNamespace
import pytest
import rclpy
import yaml

from dharma_utils.ros import compat
import dharma_utils.ros.launch as dl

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
    defaults[f'/**/{NODE}']['ros__parameters'].update(extra)
    config = tmp_path / 'share' / 'config'
    config.mkdir(parents=True)
    (config / 'control_params.yaml').write_text(yaml.safe_dump(defaults))
    return str(config.parent)


def launched(launch, arguments: dict, namespace: str = '') -> list:
    """Run the launch file's node setup; return the --params-file paths of the mux."""
    context = LaunchContext()
    for argument in launch.generate_launch_description().get_launch_arguments():
        value = arguments.get(argument.name, argument.default_value[0].text)
        context.launch_configurations[argument.name] = value
    if namespace:
        PushRosNamespace(namespace).execute(context)  # as a group around the include does
    (action,) = [a for a in launch._nodes(context) if isinstance(a, Node)]
    action._perform_substitutions(context)  # writes the dicts as launch_ros does
    texts = [s.text for part in action.cmd for s in part if isinstance(s, TextSubstitution)]
    return [texts[i + 1] for i, t in enumerate(texts) if t == '--params-file']


def effective(files: list, names: tuple, namespace: str = '') -> dict:
    """Return the values rcl gives the mux started with these parameter files."""
    args = ['--ros-args'] + [x for f in files for x in ('--params-file', f)]
    compat.init()
    try:
        probe = rclpy.create_node(
            NODE,
            namespace=namespace or None,
            cli_args=args,
            automatically_declare_parameters_from_overrides=True,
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


def flat(values: dict, prefix: str = '') -> dict:
    """Return the dotted parameter names of a ros__parameters mapping with their values."""
    found = {}
    for key, value in values.items():
        if isinstance(value, dict):
            found.update(flat(value, f'{prefix}{key}.'))
        else:
            found[f'{prefix}{key}'] = value
    return found


def test_the_mux_section_of_the_defaults_matches_any_namespace():
    """The defaults key the mux '/**/control_mux_node', so the stack runs under a namespace."""
    data = yaml.safe_load((ROOT / 'config' / 'control_params.yaml').read_text())
    # '/**' first: rcl applies the sections in the order their names first appear
    assert list(data) == ['/**', f'/**/{NODE}']


@pytest.mark.parametrize('foxy', [False, True], ids=['distro', 'foxy-copies'])
def test_a_namespaced_mux_reads_the_defaults(monkeypatch, foxy):
    """Under PushRosNamespace('robot1') the mux gets its section of the defaults file."""
    if foxy:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    data = yaml.safe_load((ROOT / 'config' / 'control_params.yaml').read_text())
    expected = flat(data[f'/**/{NODE}']['ros__parameters'])
    expected['use_sim_time'] = True  # the launch argument wins in a namespace too
    files = launched(load_launch(), {'use_sim_time': 'true'}, namespace='robot1')
    assert effective(files, tuple(expected), '/robot1') == expected


def test_an_override_under_the_full_name_beats_the_defaults_in_a_namespace(tmp_path):
    """A params_file value under /robot1/control_mux_node wins over the default."""
    params = tmp_path / 'params.yaml'
    params.write_text(yaml.safe_dump({f'/robot1/{NODE}': {'ros__parameters': {'mode': 'remote'}}}))
    files = launched(load_launch(), {'params_file': str(params)}, namespace='robot1')
    values = effective(files, ('mode', 'nav_timeout_sec'), '/robot1')
    assert values == {'mode': 'remote', 'nav_timeout_sec': 0.5}


def test_on_foxy_a_file_naming_the_namespaced_mux_twice_stops_the_launch(tmp_path, monkeypatch):
    """Foxy copies: the mux as '/**/<node>' and as '/robot1/<node>' in one file is refused."""
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    params = tmp_path / 'params.yaml'
    section = {'ros__parameters': {'mode': 'remote'}}
    params.write_text(yaml.safe_dump({f'/**/{NODE}': section, f'/robot1/{NODE}': section}))
    with pytest.raises(ValueError, match=f'both name /robot1/{NODE}'):
        launched(load_launch(), {'params_file': str(params)}, namespace='robot1')
