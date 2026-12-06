"""perception.launch.py: a set launch argument wins over every params file, on Foxy too."""

from __future__ import annotations

import importlib.util
from pathlib import Path

from launch.substitutions import TextSubstitution
from launch.utilities import perform_substitutions
import pytest
import rclpy
import yaml

from dharma_utils.ros import compat
from launch import LaunchContext

ROOT = Path(__file__).resolve().parents[2]
LAUNCH_FILE = ROOT / 'launch' / 'perception.launch.py'
ARGS = {
    'params_file': '',
    'robot_params': '',
    'use_sim_time': '',
    'log_level': 'info',
    'fiducials': 'true',
    'fiducials_detector': 'apriltag',
    'camera_image': '/camera/image',
    'camera_info': '/camera/info',
    'draw_tags': 'false',
}
NODES = ('lidar_sector_node', 'apriltag_throttle', 'apriltag')


@pytest.fixture
def launch(monkeypatch):
    """The launch file as a module, reading config/ from the source tree."""
    spec = importlib.util.spec_from_file_location('perception_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: str(ROOT))
    return module


def nodes(launch, **values) -> dict:
    """Return name -> Node action for the launch arguments, substitutions performed."""
    context = LaunchContext()
    context.launch_configurations.update({**ARGS, **values})
    actions = launch._nodes(context)
    for action in actions:
        action._perform_substitutions(context)  # writes the dicts as launch_ros does
    return {a.node_name.split('/')[-1]: a for a in actions}


def effective(action, name: str, names: tuple) -> dict:
    """Return the values rcl gives the node for the --params-file arguments of action."""
    texts = [s.text for part in action.cmd for s in part if isinstance(s, TextSubstitution)]
    files = [texts[i + 1] for i, text in enumerate(texts) if text == '--params-file']
    args = ['--ros-args'] + [x for f in files for x in ('--params-file', f)]
    compat.init()
    try:
        probe = rclpy.create_node(
            name, cli_args=args, automatically_declare_parameters_from_overrides=True
        )
        values = {n: probe.get_parameter(n).value for n in names if probe.has_parameter(n)}
        probe.destroy_node()
        return values
    finally:
        compat.try_shutdown()


def node_sections(path: Path, values: dict, names=NODES) -> str:
    """Write a params file with values in the section of every node; return its path."""
    path.write_text(yaml.safe_dump({n: {'ros__parameters': dict(values)} for n in names}))
    return str(path)


def test_use_sim_time_wins_over_a_node_section_of_params_file(launch, tmp_path):
    """Foxy applies a node's section over /** whatever the order: the argument is in both."""
    params = node_sections(tmp_path / 'site.yaml', {'use_sim_time': False})
    actions = nodes(launch, use_sim_time='true', params_file=params)
    for name in NODES:
        assert effective(actions[name], name, ('use_sim_time',)) == {'use_sim_time': True}, name
    kept = effective(actions['apriltag_throttle'], 'apriltag_throttle', ('rate_hz',))
    assert kept == {'rate_hz': 5.0}  # the defaults file still applies


def test_empty_arguments_never_override(launch, tmp_path):
    params = node_sections(tmp_path / 'site.yaml', {'use_sim_time': True}, ('lidar_sector_node',))
    action = nodes(launch, params_file=params)['lidar_sector_node']
    assert effective(action, 'lidar_sector_node', ('use_sim_time',)) == {'use_sim_time': True}


def test_arguments_of_the_launch_contract(launch):
    names = {a.name for a in launch.generate_launch_description().get_launch_arguments()}
    assert {'params_file', 'robot_params', 'use_sim_time', 'log_level'} <= names


def test_the_stacks_detector_is_the_default(launch):
    """apriltag_ros is installed by no manifest: aruco_detector_node runs unless asked."""
    arguments = launch.generate_launch_description().get_launch_arguments()
    (detector,) = [a for a in arguments if a.name == 'fiducials_detector']
    assert ''.join(s.text for s in detector.default_value) == 'aruco'


def test_fiducials_detector_selects_apriltag_or_aruco(launch):
    """fiducials_detector:=aruco runs aruco_detector_node on the throttled camera instead."""

    def active(**values):
        return active_names(launch, **values)

    assert {'apriltag', 'apriltag_throttle'} <= active() and 'aruco_detector_node' not in active()
    aruco = active(fiducials_detector='aruco')
    assert 'aruco_detector_node' in aruco and 'apriltag' not in aruco
    assert 'apriltag_throttle' in aruco
    assert not {'apriltag', 'aruco_detector_node'} & active(fiducials='false')
    with pytest.raises(ValueError, match='fiducials_detector'):
        active(fiducials_detector='qr')


def active_names(launch, **values) -> set:
    """Return the names of the nodes whose condition holds for the launch arguments."""
    context = LaunchContext()
    context.launch_configurations.update({**ARGS, **values})
    acts = launch._nodes(context)
    on = [a for a in acts if a.condition is None or a.condition.evaluate(context)]
    for action in on:
        action._perform_substitutions(context)
    return {a.node_name.split('/')[-1] for a in on}


def test_fiducials_are_off_by_default(launch):
    """With the declared defaults only lidar_sector_node runs: no camera throttle, no detector."""
    context = LaunchContext()
    arguments = launch.generate_launch_description().get_launch_arguments()
    defaults = {a.name: perform_substitutions(context, a.default_value) for a in arguments}
    assert defaults['fiducials'] == 'false'
    assert active_names(launch, **defaults) == {'lidar_sector_node'}


def test_boolean_arguments_take_every_boolean_word(launch):
    """yes / on / no / off work like true / false for fiducials, draw_tags and use_sim_time."""
    assert 'apriltag_throttle' not in active_names(launch, fiducials='off')
    assert 'apriltag_draw_node' in active_names(launch, draw_tags='yes')
    action = nodes(launch, use_sim_time='on')['lidar_sector_node']
    assert effective(action, 'lidar_sector_node', ('use_sim_time',)) == {'use_sim_time': True}


@pytest.mark.parametrize('name', ['fiducials', 'draw_tags', 'use_sim_time'])
def test_a_word_that_is_not_a_boolean_raises(launch, name):
    with pytest.raises(ValueError, match=name):
        nodes(launch, **{name: 'maybe'})


@pytest.mark.parametrize('argument', ['params_file', 'robot_params'])
def test_a_missing_parameter_file_raises(launch, tmp_path, argument):
    with pytest.raises(FileNotFoundError, match='does not exist'):
        nodes(launch, **{argument: str(tmp_path / 'missing.yaml')})


@pytest.mark.parametrize('argument', ['params_file', 'robot_params'])
def test_a_leading_tilde_in_a_parameter_file_is_the_home_directory(
    launch, tmp_path, monkeypatch, argument
):
    monkeypatch.setenv('HOME', str(tmp_path))
    node_sections(tmp_path / 'site.yaml', {'rate_hz': 2.0}, ('apriltag_throttle',))
    action = nodes(launch, **{argument: '~/site.yaml'})['apriltag_throttle']
    assert effective(action, 'apriltag_throttle', ('rate_hz',)) == {'rate_hz': 2.0}
