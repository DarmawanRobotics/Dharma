"""localization.launch.py: set launch arguments win over the defaults file, on Foxy too."""

from __future__ import annotations

import importlib.util
from pathlib import Path

from launch.substitutions import TextSubstitution
import pytest
import rclpy

from dharma_utils.ros import compat
from launch import LaunchContext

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
NAMES = ('sites_dir', 'tags_file', 'use_sim_time')


@pytest.fixture
def launch(monkeypatch):
    """The launch file as a module, reading config/ from the source tree."""
    spec = importlib.util.spec_from_file_location('localization_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: str(ROOT))
    return module


def effective(launch, namespace: str = '', **values) -> dict:
    """Return the parameters rcl gives localization_node in namespace for the launch arguments."""
    context = LaunchContext()
    context.launch_configurations.update({**ARGS, **values})
    (action,) = launch.launch_node(context)
    action._perform_substitutions(context)  # writes the dicts as launch_ros does
    texts = [s.text for part in action.cmd for s in part if isinstance(s, TextSubstitution)]
    files = [texts[i + 1] for i, text in enumerate(texts) if text == '--params-file']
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
