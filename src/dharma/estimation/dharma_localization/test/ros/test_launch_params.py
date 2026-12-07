"""localization.launch.py: set launch arguments win over the defaults file, on Foxy too."""

from __future__ import annotations

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.substitutions import TextSubstitution
import pytest
import rclpy
import yaml

from dharma_utils.ros import compat

ROOT = Path(__file__).resolve().parents[2]
LAUNCH_FILE = ROOT / 'launch' / 'localization.launch.py'
ARGS = {
    'params_file': '',
    'robot_params': '',
    'use_sim_time': '',
    'log_level': 'info',
    'tags_file': '',
    'sites_dir': '',
}
NAMES = ('sites_dir', 'tags_file', 'use_sim_time', 'imu_frame', 'tag.auto_localize')
MARK = 'tag.auto_localize'  # set by the defaults file alone, so it shows that the file arrived
FOXY_REWRITE = pytest.mark.parametrize('wildcard', [True, False], ids=['distro', 'foxy-rewrite'])


@pytest.fixture
def launch(monkeypatch):
    """The launch file as a module, reading config/ from the source tree."""
    spec = importlib.util.spec_from_file_location('localization_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: str(ROOT))
    return module


def params_files(launch, pushed: str = '', **values) -> list:
    """Return the --params-file paths the launch gives the node for the launch arguments."""
    context = LaunchContext()
    context.launch_configurations.update({**ARGS, **values})
    if pushed:
        context.launch_configurations['ros_namespace'] = pushed  # as PushRosNamespace does
    (action,) = launch.launch_node(context)
    action._perform_substitutions(context)  # writes the dicts as launch_ros does
    texts = [s.text for part in action.cmd for s in part if isinstance(s, TextSubstitution)]
    return [texts[i + 1] for i, text in enumerate(texts) if text == '--params-file']


def effective(launch, namespace: str = '', pushed: str = '', **values) -> dict:
    """Return the parameters rcl gives localization_node in namespace for the launch arguments."""
    files = params_files(launch, pushed, **values)
    args = ['--ros-args'] + [x for f in files for x in ('--params-file', f)]
    compat.init()
    try:
        probe = rclpy.create_node(
            launch.NODE,
            namespace=namespace,
            cli_args=args,
            automatically_declare_parameters_from_overrides=True,
        )
        found = {n: probe.get_parameter(n).value for n in NAMES if probe.has_parameter(n)}
        probe.destroy_node()
        return found
    finally:
        compat.try_shutdown()


def test_set_arguments_win_over_the_defaults_file(launch):
    """Foxy applies the node's section of the defaults over /** whatever the file order."""
    values = effective(launch, sites_dir='/srv/sites', tags_file='/srv/sites/a/tags.json')
    assert values['sites_dir'] == '/srv/sites'
    assert values['tags_file'] == '/srv/sites/a/tags.json'


def test_empty_arguments_keep_the_defaults(launch):
    """The defaults file leaves sites_dir to the dataclass default (dharma_utils SITES_DIR)."""
    values = effective(launch, use_sim_time='true')
    assert 'sites_dir' not in values and values['tags_file'] == ''
    assert values['use_sim_time'] is True


def test_set_arguments_reach_a_node_in_a_namespace(launch):
    """They also travel in a /** file: the one under the plain node name misses a namespace."""
    values = effective(launch, namespace='/robot1', sites_dir='/srv/sites', use_sim_time='true')
    assert values['sites_dir'] == '/srv/sites' and values['use_sim_time'] is True


@pytest.mark.parametrize(
    ('key', 'arrives'),
    [('/**', True), ('/robot1/localization_node', True), ('localization_node', False)],
    ids=['wildcard', 'full name', 'plain name'],
)
def test_the_key_of_a_params_file_decides_what_reaches_a_namespace(launch, tmp_path, key, arrives):
    """rcl matches the full node name: /** and /<ns>/<node> arrive, the plain node name not."""
    product = tmp_path / 'product.yaml'
    product.write_text(f'{key}:\n  ros__parameters:\n    tags_file: /srv/sites/a/tags.json\n')
    values = effective(launch, namespace='/robot1', params_file=str(product))
    assert (values.get('tags_file') == '/srv/sites/a/tags.json') is arrives


def rewrite_unless(monkeypatch, launch, wildcard: bool) -> None:
    """Make the launch rewrite the '/**/' sections as on Foxy unless wildcard (and rcl has it)."""
    monkeypatch.setattr(launch.dl, 'WILDCARD_SECTIONS', wildcard and launch.dl.WILDCARD_SECTIONS)


def assert_foxy_copy(launch, wildcard: bool, pushed: str = 'robot1', **values) -> None:
    """Unless wildcard, the node gets its own copy of the defaults keyed '/**', no '/**/' left."""
    if wildcard:
        return
    keys = set()
    for name in params_files(launch, pushed, **values):
        with open(name) as f:
            keys |= {str(key) for key in yaml.safe_load(f) or {}}
    assert '/**' in keys
    assert not [key for key in keys if key.startswith('/**/')]


@FOXY_REWRITE
def test_the_defaults_file_reaches_a_node_under_a_pushed_namespace(launch, monkeypatch, wildcard):
    """H10: the '/**/localization_node' section reaches /robot1/localization_node, Foxy too."""
    rewrite_unless(monkeypatch, launch, wildcard)
    values = effective(launch, namespace='/robot1', pushed='robot1')
    assert values.get(MARK) is True
    assert_foxy_copy(launch, wildcard)


@FOXY_REWRITE
def test_set_arguments_win_over_the_defaults_under_a_namespace(launch, monkeypatch, wildcard):
    """The launch arguments still beat the defaults once the section is renamed for Foxy."""
    rewrite_unless(monkeypatch, launch, wildcard)
    values = effective(launch, namespace='/robot1', pushed='robot1', tags_file='/srv/a.json')
    assert values['tags_file'] == '/srv/a.json' and values[MARK] is True
    assert_foxy_copy(launch, wildcard, tags_file='/srv/a.json')


@FOXY_REWRITE
@pytest.mark.parametrize('key', ['/**', '/**/localization_node'], ids=['wildcard', 'node'])
def test_a_product_file_beats_the_defaults_under_a_namespace(
    launch, monkeypatch, tmp_path, wildcard, key
):
    """A params_file keyed '/**' or '/**/localization_node' wins over the defaults, Foxy too."""
    rewrite_unless(monkeypatch, launch, wildcard)
    product = tmp_path / 'product.yaml'
    product.write_text(f'{key}:\n  ros__parameters:\n    tag:\n      auto_localize: false\n')
    values = effective(launch, namespace='/robot1', pushed='robot1', params_file=str(product))
    assert values[MARK] is False
    assert_foxy_copy(launch, wildcard, params_file=str(product))


def test_foxy_refuses_a_file_that_names_the_node_twice_under_a_namespace(
    launch, monkeypatch, tmp_path
):
    """On Foxy a '/<ns>/<node>' section beats '/**/<node>' whatever the order: the launch stops."""
    rewrite_unless(monkeypatch, launch, False)
    product = tmp_path / 'product.yaml'
    section = '  ros__parameters:\n    imu_frame: {}\n'
    product.write_text(
        '/**/localization_node:\n'
        + section.format('a')
        + '/robot1/localization_node:\n'
        + section.format('b')
    )
    with pytest.raises(ValueError, match='/robot1/localization_node'):
        params_files(launch, 'robot1', params_file=str(product))
