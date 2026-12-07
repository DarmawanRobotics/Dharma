"""perception.launch.py: a set launch argument wins over every params file, on Foxy too."""

from __future__ import annotations

import importlib.util
from pathlib import Path

from launch.substitutions import TextSubstitution
from launch.utilities import perform_substitutions
from launch_ros.actions import Node, PushRosNamespace
import pytest
import rclpy
import yaml

from dharma_utils.ros import compat
import dharma_utils.ros.launch as dl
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


def nodes(launch, namespace: str = '', **values) -> dict:
    """Return name -> Node action for the launch arguments, substitutions performed."""
    context = LaunchContext()
    context.launch_configurations.update({**ARGS, **values})
    if namespace:
        PushRosNamespace(namespace).execute(context)
    actions = launch._nodes(context)
    for action in actions:
        action._perform_substitutions(context)  # writes the dicts as launch_ros does
    return {a.node_name.split('/')[-1]: a for a in actions}


def effective(action, name: str, names: tuple) -> dict:
    """Return the values rcl gives the node for the --params-file arguments of action."""
    texts = [s.text for part in action.cmd for s in part if isinstance(s, TextSubstitution)]
    files = [texts[i + 1] for i, text in enumerate(texts) if text == '--params-file']
    args = ['--ros-args'] + [x for f in files for x in ('--params-file', f)]
    namespace = action.expanded_node_namespace
    compat.init()
    try:
        probe = rclpy.create_node(
            name,
            namespace=None if namespace == Node.UNSPECIFIED_NODE_NAMESPACE else namespace,
            cli_args=args,
            automatically_declare_parameters_from_overrides=True,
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


def test_every_node_section_of_the_defaults_matches_any_namespace():
    """The defaults key each node '/**/<node>', so the stack runs under a namespace."""
    data = yaml.safe_load((ROOT / 'config' / 'perception_params.yaml').read_text())
    # '/**' first: rcl applies the sections in the order their names first appear
    assert next(iter(data)) == '/**'
    assert set(data) == {'/**', *(f'/**/{n}' for n in (*NODES, 'aruco_detector_node'))}


def test_the_defaults_declare_no_site_tags():
    """Tag ids, frames and sizes come from the site's tags file only, not from the defaults."""
    data = yaml.safe_load((ROOT / 'config' / 'perception_params.yaml').read_text())
    assert 'tag' not in data['/**/apriltag']['ros__parameters']
    values = yaml.safe_dump(data)
    assert 'base_map' not in values and 'charging_dock' not in values


@pytest.mark.parametrize('namespace', ['', 'robot1', '/robot1/arm'])
@pytest.mark.parametrize('foxy', [False, True], ids=['distro', 'foxy-copies'])
def test_a_namespaced_node_reads_the_defaults(launch, monkeypatch, namespace, foxy):
    """Under PushRosNamespace each node still gets its section of the defaults file."""
    if foxy:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    actions = nodes(launch, namespace=namespace, use_sim_time='true')
    sector = actions['lidar_sector_node']
    if namespace:
        assert sector.node_name == dl.full_name('lidar_sector_node', namespace)
    names = ('input.timeout_sec', 'front.num_sectors', 'use_sim_time')
    assert effective(sector, 'lidar_sector_node', names) == {
        'input.timeout_sec': 0.5,
        'front.num_sectors': 32,
        'use_sim_time': True,
    }
    throttle = effective(actions['apriltag_throttle'], 'apriltag_throttle', ('rate_hz',))
    assert throttle == {'rate_hz': 5.0}


def write(path: Path, data: dict) -> str:
    """Write a params file of section -> ros__parameters; return its path."""
    path.write_text(yaml.safe_dump({k: {'ros__parameters': v} for k, v in data.items()}))
    return str(path)


@pytest.mark.parametrize('namespace', ['', 'robot1'])
@pytest.mark.parametrize('foxy', [False, True], ids=['distro', 'foxy-copies'])
@pytest.mark.parametrize('section_in', ['robot_params', 'params_file'])
def test_a_robot_key_in_a_node_section_and_in_a_wildcard_file_is_kept(
    launch, tmp_path, monkeypatch, namespace, foxy, section_in
):
    """robot.* under '/**/<node>' beats '/**' in any file order; the other '/**' keys stay."""
    if foxy:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    section = {'robot': {'frames': {'base': 'node_base'}}}
    shared = {'robot': {'frames': {'base': 'shared_base', 'odom': 'shared_odom'}}}
    files = {
        'robot_params': {'/**/lidar_sector_node': {'ros__parameters': section}},
        'params_file': {'/**': {'ros__parameters': shared}},
    }
    if section_in == 'params_file':
        files = {
            'robot_params': {'/**': {'ros__parameters': shared}},
            'params_file': {'/**/lidar_sector_node': {'ros__parameters': section}},
        }
    for argument, data in files.items():
        (tmp_path / f'{argument}.yaml').write_text(yaml.safe_dump(data))
    paths = {argument: str(tmp_path / f'{argument}.yaml') for argument in files}
    action = nodes(launch, namespace=namespace, **paths)['lidar_sector_node']
    names = ('robot.frames.base', 'robot.frames.odom')
    assert effective(action, 'lidar_sector_node', names) == {
        'robot.frames.base': 'node_base',
        'robot.frames.odom': 'shared_odom',
    }


@pytest.mark.parametrize('namespace', ['', 'robot1'])
@pytest.mark.parametrize('foxy', [False, True], ids=['distro', 'foxy-copies'])
def test_a_wildcard_key_of_a_later_file_loses_to_the_defaults_and_is_reported(
    launch, tmp_path, monkeypatch, namespace, foxy
):
    """The defaults name '/**' before '/**/<node>': a '/**' key never changes a default."""
    if foxy:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    recorder = Recorder()
    monkeypatch.setattr(launch, 'LOGGER', recorder)
    site = write(tmp_path / 'site.yaml', {'/**': {'front': {'num_sectors': 16}}})
    action = nodes(launch, namespace=namespace, params_file=site)['lidar_sector_node']
    names = ('front.num_sectors',)
    assert effective(action, 'lidar_sector_node', names) == {'front.num_sectors': 32}
    (warning,) = recorder.warnings
    assert 'front.num_sectors' in warning and site in warning and 'perception_params' in warning


@pytest.mark.parametrize('namespace', ['', 'robot1'])
@pytest.mark.parametrize('foxy', [False, True], ids=['distro', 'foxy-copies'])
@pytest.mark.parametrize(
    ('other', 'other_in'),
    [
        ('/**', 'robot_params'),
        ('/**', 'params_file'),
        ('/**/lidar_sector_node', 'robot_params'),
        ('/**/lidar_sector_node', 'params_file'),
        ('bare', 'robot_params'),
    ],
)
def test_an_override_under_the_full_name_wins(
    launch, tmp_path, monkeypatch, namespace, foxy, other, other_in
):
    """The full name beats '/**' and '/**/<node>' in any file order, and an earlier exact name."""
    if foxy:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    if other == 'bare':  # in a namespace a bare name matches nothing: its full name instead
        other = dl.full_name('lidar_sector_node', namespace) if namespace else 'lidar_sector_node'
    full = dl.full_name('lidar_sector_node', namespace)
    shared = {'robot': {'frames': {'base': 'shared_base', 'odom': 'shared_odom'}}}
    own = {'robot': {'frames': {'base': 'node_base'}}}
    sections = {other_in: {other: shared}}
    sections['params_file' if other_in == 'robot_params' else 'robot_params'] = {full: own}
    paths = {arg: write(tmp_path / f'{arg}.yaml', data) for arg, data in sections.items()}
    action = nodes(launch, namespace=namespace, **paths)['lidar_sector_node']
    names = ('robot.frames.base', 'robot.frames.odom', 'front.num_sectors')
    assert effective(action, 'lidar_sector_node', names) == {
        'robot.frames.base': 'node_base',
        'robot.frames.odom': 'shared_odom',
        'front.num_sectors': 32,
    }


@pytest.mark.parametrize('foxy', [False, True], ids=['distro', 'foxy-copies'])
def test_use_sim_time_wins_over_a_full_name_section_in_a_namespace(
    launch, tmp_path, monkeypatch, foxy
):
    """Under robot1 a set argument beats '/robot1/<node>: use_sim_time: false' of a file."""
    if foxy:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    names = [dl.full_name(n, 'robot1') for n in NODES]
    params = node_sections(tmp_path / 'site.yaml', {'use_sim_time': False}, names)
    actions = nodes(launch, namespace='robot1', use_sim_time='true', params_file=params)
    for name in NODES:
        assert effective(actions[name], name, ('use_sim_time',)) == {'use_sim_time': True}, name


def test_foxy_refuses_a_file_that_names_a_namespaced_node_twice(launch, tmp_path, monkeypatch):
    """Foxy copies: '/**/<node>' and '/robot1/<node>' in one file have no Galactic+ order."""
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    keys = ('/**/lidar_sector_node', '/robot1/lidar_sector_node')
    params = node_sections(tmp_path / 'site.yaml', {'use_sim_time': False}, keys)
    with pytest.raises(ValueError, match='both name /robot1/lidar_sector_node'):
        nodes(launch, namespace='robot1', params_file=params)


class Recorder:
    """Stand-in for the launch file's logger: keeps the warnings."""

    def __init__(self):
        self.warnings = []

    def warning(self, message, *args):
        self.warnings.append(message % args if args else message)


@pytest.mark.parametrize('namespace', ['', 'robot1'])
@pytest.mark.parametrize('foxy', [False, True], ids=['distro', 'foxy-copies'])
def test_a_later_wildcard_override_that_loses_to_an_exact_section_is_reported(
    launch, tmp_path, monkeypatch, namespace, foxy
):
    """rcl applies the node's bare or full name after '/**/<node>': the earlier file wins."""
    if foxy:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    recorder = Recorder()
    monkeypatch.setattr(launch, 'LOGGER', recorder)
    exact = 'lidar_sector_node' if not namespace else '/robot1/lidar_sector_node'
    robot = node_sections(tmp_path / 'robot.yaml', {'front': {'num_sectors': 8}}, (exact,))
    site = node_sections(
        tmp_path / 'site.yaml', {'front': {'num_sectors': 16}}, ('/**/lidar_sector_node',)
    )
    action = nodes(launch, namespace=namespace, robot_params=robot, params_file=site)
    names = ('front.num_sectors',)
    assert effective(action['lidar_sector_node'], 'lidar_sector_node', names) == {
        'front.num_sectors': 8
    }
    (warning,) = recorder.warnings
    assert 'front.num_sectors' in warning and site in warning and robot in warning


def test_a_later_exact_section_is_not_reported(launch, tmp_path, monkeypatch):
    """The hub's bare section in params_file wins over robot_params '/**/<node>' as expected."""
    recorder = Recorder()
    monkeypatch.setattr(launch, 'LOGGER', recorder)
    values = {'front': {'num_sectors': 8}}
    robot = node_sections(tmp_path / 'robot.yaml', values, ('/**/lidar_sector_node',))
    site = node_sections(tmp_path / 'site.yaml', values, ('lidar_sector_node',))
    nodes(launch, robot_params=robot, params_file=site)
    assert recorder.warnings == []
