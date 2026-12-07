"""odometry.launch.py: argument parsing, params file order, #17, method external; configs."""

from __future__ import annotations

from pathlib import Path
import shutil
import subprocess

from launch import LaunchContext
from launch.substitutions import TextSubstitution
from launch_ros.actions import Node
import pytest
import rclpy
import yaml

from dharma_utils.ros import compat
import dharma_utils.ros.launch as dl

ROOT = Path(__file__).resolve().parents[2]
LAUNCH_FILE = ROOT / 'launch' / 'odometry.launch.py'
FAST_LIO = 'fastlio_mapping_node'
DEFAULTS = {
    'method': 'external',
    'params_file': '',
    'robot_params': '',
    'site_config': '',
    'use_sim_time': '',
    'log_level': 'info',
    'save_map': 'false',
    'wait_still': 'true',
    'respawn': 'true',
    'leg_odom_topic': '',
    'fast_lio_params_file': '',
}


def args(**values):
    merged = {**DEFAULTS, **values}
    return lambda name: merged[name]


def context(**values) -> LaunchContext:
    ctx = LaunchContext()
    ctx.launch_configurations.update({**DEFAULTS, **values})
    return ctx


def test_show_args_smoke():
    ros2 = shutil.which('ros2')
    if ros2 is None:
        pytest.skip('ros2 CLI not available')
    result = subprocess.run(
        [ros2, 'launch', str(LAUNCH_FILE), '--show-args'],
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    for name in DEFAULTS:
        assert f"'{name}'" in result.stdout
    removed_args = ('localization', 'record', 'sites_dir', 'tags_config_file')
    for removed in (*removed_args, 'leg_kilo_config_file', 'leg_kilo_viewer'):
        assert f"'{removed}'" not in result.stdout


def test_external_starts_only_the_monitor(launch_module):
    actions = launch_module.launch_setup(context())
    assert len(actions) == 1 and isinstance(actions[0], Node)


def test_method_defaults_to_external(launch_module, monkeypatch):
    """No estimator by default: a product chooses one (method:= or $ODOMETRY)."""
    monkeypatch.delenv('ODOMETRY', raising=False)
    entities = launch_module.generate_launch_description().entities
    (method,) = [a for a in entities if getattr(a, 'name', None) == 'method']
    assert method.default_value[0].text == 'external'


def test_defaults_name_no_sensor_or_estimator():
    """A2: sensor and estimator names live in a preset or the robot file, never in the defaults."""
    from dharma_odometry.core.config import MonitorConfig, StillConfig

    text = (ROOT / 'config' / 'odometry_params.yaml').read_text()
    for word in ('livox', '/Odometry', 'camera_init', 'cloud_registered'):
        assert word not in text
    assert StillConfig().imu_topic == ''
    assert MonitorConfig().odom_topic == '' and MonitorConfig().imu_topic == ''
    assert not MonitorConfig().restart.at_origin


def test_no_estimator_is_a_dependency():
    """A3: FAST-LIO (GPL-2.0) is built from source by the product that chooses it."""
    manifest = (ROOT / 'package.xml').read_text()
    for name in ('fast_lio', 'legkilo', 'livox_ros_driver2'):
        assert f'<exec_depend>{name}</exec_depend>' not in manifest


def test_unknown_method_fails(launch_module):
    with pytest.raises(ValueError, match='method'):
        launch_module.launch_setup(context(method='lio_sam'))


def test_leg_kilo_is_no_longer_a_method(launch_module):
    """Leg-KILO was dropped: the launch says so and points to method:=external."""
    assert 'leg_kilo' not in launch_module.methods()
    with pytest.raises(ValueError, match=r'leg_kilo.*method:=external'):
        launch_module.launch_setup(context(method='leg_kilo'))


def test_missing_site_config_fails_the_launch(launch_module):
    """#17: a mistyped site_config was silently ignored."""
    with pytest.raises(FileNotFoundError, match='/no/such/site'):
        launch_module.launch_setup(context(site_config='/no/such/site.yaml'))
    with pytest.raises(FileNotFoundError, match='/no/such/params'):
        launch_module.parameter_files(args(params_file='/no/such/params.yaml'))
    with pytest.raises(FileNotFoundError, match='fast_lio_params_file'):
        launch_module.launch_setup(context(method='fast_lio', fast_lio_params_file='/no/f.yaml'))


@pytest.mark.parametrize('name', ['use_sim_time', 'save_map', 'wait_still', 'respawn'])
def test_a_word_that_is_not_a_boolean_fails(launch_module, name):
    """T6: 'ture' or 'enabled' was read as false; now it stops the launch with the name."""
    with pytest.raises(ValueError, match=name):
        launch_module.launch_setup(context(method='fast_lio', **{name: 'ture'}))


def test_parameter_files_in_order(launch_module, tmp_path):
    robot, params, site = (tmp_path / n for n in ('robot.yaml', 'params.yaml', 'site.yaml'))
    for f in (robot, params, site):
        f.write_text('{}\n')
    files = launch_module.parameter_files(
        args(robot_params=str(robot), params_file=str(params), site_config=str(site))
    )
    assert files == [
        str(ROOT / 'config' / 'odometry_params.yaml'),
        str(robot),
        str(params),
        str(site),
    ]
    assert launch_module.parameter_files(args()) == [str(ROOT / 'config' / 'odometry_params.yaml')]


def params_files(action: Node, ctx: LaunchContext) -> list[str]:
    """Return the --params-file arguments of a launch action, in order."""
    action._perform_substitutions(ctx)
    texts = [s.text for part in action.cmd for s in part if isinstance(s, TextSubstitution)]
    return [texts[i + 1] for i, text in enumerate(texts) if text == '--params-file']


def test_empty_arguments_never_override(launch_module, monkeypatch):
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', True)  # Foxy gets a rewritten copy instead
    ctx = context()
    (monitor,) = launch_module.launch_setup(ctx)
    assert params_files(monitor, ctx) == [str(ROOT / 'config' / 'odometry_params.yaml')]
    ctx = context(use_sim_time='false', leg_odom_topic=' /legs ')
    (monitor,) = launch_module.launch_setup(ctx)
    overrides = yaml.safe_load(Path(params_files(monitor, ctx)[1]).read_text())
    values = overrides['/odometry_monitor_node']['ros__parameters']
    assert values == {'use_sim_time': False, 'leg_odom_topic': '/legs'}


def test_gate_prefix_carries_every_file(launch_module):
    files = ['/a/odometry_params.yaml', '/b/site config.yaml']
    prefix = launch_module.gate_prefix(args(), files)
    assert prefix.startswith('/opt/odo/lib/dharma_odometry/wait_still --params-file ')
    assert "'/b/site config.yaml'" in prefix and prefix.endswith(' --')
    assert launch_module.gate_prefix(args(wait_still='false'), files) is None


def test_fast_lio_gets_the_estimator_and_the_monitor(launch_module):
    actions = launch_module.launch_setup(context(method='fast_lio'))
    assert len(actions) == 2


def test_fast_lio_does_not_estimate_the_factory_extrinsic():
    """#8: the Mid-360 IMU is factory calibrated."""
    config = yaml.safe_load((ROOT / 'config' / 'fast_lio.yaml').read_text())
    mapping = config['/**/fastlio_mapping_node']['ros__parameters']['mapping']
    assert mapping['extrinsic_est_en'] is False


def test_default_params_are_known_parameters():
    """Every key of config/odometry_params.yaml is a declared parameter (typo guard)."""
    from dharma_odometry.core.config import MonitorConfig, StillConfig
    from dharma_utils.config import entries

    config = yaml.safe_load((ROOT / 'config' / 'odometry_params.yaml').read_text())
    for section, cls in (('odometry_gate', StillConfig), ('odometry_monitor_node', MonitorConfig)):
        names = {e.name for e in entries(cls)}
        assert set(config[f'/**/{section}']['ros__parameters']) <= names


PRESET = Path('config') / 'presets' / 'fast_lio.yaml'
PRESET_KEYS = {
    'node',
    'lidar_param',
    'imu_param',
    'params_argument',
    'input_type',
    'lidars',
    'needs_imu',
}
# robot.odometry fields of the robot profile (sensors design, section 2.2)
ROBOT_ODOMETRY = {
    'method',
    'params_file',
    'lidars',
    'imu',
    'mode',
    'topic',
    'rate_hz',
    'world_frame',
    'body_frame',
    'urdf_frame',
    'cloud_topic',
}


def test_fast_lio_preset_is_installed():
    from ament_index_python.packages import get_package_share_directory

    assert (Path(get_package_share_directory('dharma_odometry')) / PRESET).is_file()


def test_the_estimator_preset_follows_the_defaults(launch_module):
    """The launch reads the method's preset: it comes right after the package defaults."""
    files = launch_module.parameter_files(args(method='fast_lio'))
    assert files[0] == str(ROOT / 'config' / 'odometry_params.yaml')
    assert len(files) == 2 and Path(files[1]).parts[-3:] == PRESET.parts


def test_fast_lio_preset_names_only_known_parameters(launch_module):
    """The preset names FAST-LIO's facts with keys the bringup, the profile and the nodes know."""
    from dharma_odometry.core.config import MonitorConfig
    from dharma_utils.config import entries

    preset = yaml.safe_load((ROOT / PRESET).read_text())
    monitor_name = launch_module.MONITOR
    assert set(preset) <= {'preset', '/**', f'/**/{monitor_name}'}
    facts = preset['preset']['ros__parameters']
    assert set(facts) == PRESET_KEYS
    assert facts['node'] == FAST_LIO
    assert facts['params_argument'] in DEFAULTS
    fast_lio = yaml.safe_load((ROOT / 'config' / 'fast_lio.yaml').read_text())
    common = fast_lio[f'/**/{facts["node"]}']['ros__parameters']['common']
    for name in (facts['lidar_param'], facts['imu_param']):
        assert name.split('.', 1)[1] in common
    robot = preset['/**']['ros__parameters']['robot']
    assert set(robot) == {'odometry'} and set(robot['odometry']) <= ROBOT_ODOMETRY
    monitor = preset.get(f'/**/{monitor_name}', {}).get('ros__parameters', {})
    assert set(flatten(monitor)) <= {e.name for e in entries(MonitorConfig)}


def test_fast_lio_preset_keeps_the_origin_restart_rule(launch_module):
    """FAST-LIO starts over at the identity pose: its preset turns the origin rule on."""
    preset = yaml.safe_load((ROOT / PRESET).read_text())
    monitor = preset[f'/**/{launch_module.MONITOR}']['ros__parameters']
    assert monitor['restart'] == {'at_origin': True, 'after_gap': False}


def flatten(values: dict, prefix: str = '') -> list[str]:
    """Return the dotted names of a nested parameter dict."""
    names = []
    for key, value in values.items():
        name = f'{prefix}{key}'
        names += flatten(value, f'{name}.') if isinstance(value, dict) else [name]
    return names


def effective(action: Node, ctx: LaunchContext, name: str, names: tuple, ns: str = '') -> dict:
    """Return the parameters rcl gives the node of a launch action (dicts as launch_ros does)."""
    action._perform_substitutions(ctx)
    texts = [s.text for part in action.cmd for s in part if isinstance(s, TextSubstitution)]
    files = [texts[i + 1] for i, text in enumerate(texts) if text == '--params-file']
    ros_args = ['--ros-args'] + [x for f in files for x in ('--params-file', f)]
    compat.init()
    try:
        probe = rclpy.create_node(
            name,
            namespace=ns or None,
            cli_args=ros_args,
            automatically_declare_parameters_from_overrides=True,
        )
        found = {n: probe.get_parameter(n).value for n in names if probe.has_parameter(n)}
        probe.destroy_node()
        return found
    finally:
        compat.try_shutdown()


@pytest.mark.parametrize('ns', ['', 'robot1'])
def test_set_arguments_win_over_the_defaults_files(launch_module, ns):
    """Foxy applies a node's section of a file over /** whatever the order (both nodes)."""
    ctx = context(method='fast_lio', save_map='true', leg_odom_topic='/legs', use_sim_time='true')
    ctx.launch_configurations['ros_namespace'] = ns
    fast_lio, monitor = launch_module.launch_setup(ctx)
    names = ('pcd_save.pcd_save_en', 'use_sim_time', 'mapping.extrinsic_est_en')
    assert effective(fast_lio, ctx, 'fastlio_mapping_node', names, ns) == {
        'pcd_save.pcd_save_en': True,
        'use_sim_time': True,
        'mapping.extrinsic_est_en': False,  # the rest of config/fast_lio.yaml still applies
    }
    names = ('leg_odom_topic', 'use_sim_time')
    found = effective(monitor, ctx, 'odometry_monitor_node', names, ns)
    assert found == {'leg_odom_topic': '/legs', 'use_sim_time': True}


@pytest.mark.parametrize('ns', ['', 'robot1'])
def test_empty_arguments_keep_the_defaults_files(launch_module, ns):
    ctx = context(method='fast_lio')
    ctx.launch_configurations['ros_namespace'] = ns
    fast_lio, monitor = launch_module.launch_setup(ctx)
    found = effective(fast_lio, ctx, 'fastlio_mapping_node', ('pcd_save.pcd_save_en',), ns)
    assert found == {'pcd_save.pcd_save_en': False}  # save_map defaults to false
    found = effective(monitor, ctx, 'odometry_monitor_node', ('leg_odom_topic',), ns)
    assert found == {'leg_odom_topic': ''}


def test_fast_lio_alone_applies_its_preset(launch_module):
    """Review O2: without the bringup, method:=fast_lio kept no monitor topic or origin rule."""
    ctx = context(method='fast_lio')
    files = launch_module.parameter_files(args(method='fast_lio'))
    assert files[:2] == [str(ROOT / 'config' / 'odometry_params.yaml'), str(ROOT / PRESET)]
    _, monitor = launch_module.launch_setup(ctx)
    names = ('odom_topic', 'restart.at_origin')
    found = effective(monitor, ctx, 'odometry_monitor_node', names)
    assert found == {'odom_topic': '/Odometry', 'restart.at_origin': True}
    assert launch_module.parameter_files(args())[1:] == []  # external has no preset


def test_gate_of_an_imu_estimator_refuses_an_empty_imu_topic(launch_module):
    """Review O2: the gate released FAST-LIO unchecked when no IMU was named; now it refuses."""
    files = ['/a/odometry_params.yaml']
    assert launch_module.gate_prefix(args(method='fast_lio'), files).endswith(' --require-imu --')
    assert '--require-imu' not in launch_module.gate_prefix(args(method='external'), files)


def test_an_unknown_method_names_the_registered_ones(launch_module):
    with pytest.raises(ValueError, match=r"method:='lio_sam'.*registered: external, fast_lio"):
        launch_module.launch_setup(context(method='lio_sam'))


def test_a_registered_method_starts_its_estimator(launch_module, monkeypatch, tmp_path):
    """A package adds a method with a descriptor: the launch starts it without a code change."""
    from dharma_odometry import methods as registry

    (tmp_path / 'config').mkdir()
    (tmp_path / 'config' / 'my_lio.yaml').write_text('/**:\n  ros__parameters: {}\n')
    descriptor = {
        'estimator': {
            'package': 'my_lio',
            'executable': 'my_lio_node',
            'node': 'my_lio_node',
            'params_file': 'config/my_lio.yaml',
            'remappings': {'points': '/lidar/points'},
        },
        'publishes': {'topic': '/my_lio/odometry'},
    }
    (tmp_path / 'my_lio.yaml').write_text(yaml.safe_dump(descriptor))
    found = {
        **launch_module.methods(),
        **registry.load([('my_lio', str(tmp_path), 'my_lio.yaml')]),
    }
    monkeypatch.setattr(launch_module, 'methods', lambda: found)
    estimator, _ = launch_module.launch_setup(context(method='my_lio'))
    # Foxy's Node has no node_package property: read its private attribute there
    package = getattr(estimator, 'node_package', None) or estimator._Node__package
    assert (package, estimator._Node__node_executable) == ('my_lio', 'my_lio_node')
    rules = [tuple(s.text for part in rule for s in part) for rule in estimator._Node__remappings]
    assert rules == [('points', '/lidar/points')]
    assert launch_module.parameter_files(args(method='my_lio'))[1:] == []  # no preset


def test_the_params_file_arguments_come_from_the_descriptors(launch_module, monkeypatch):
    monkeypatch.delenv('ODOMETRY', raising=False)
    entities = launch_module.generate_launch_description().entities
    names = [getattr(a, 'name', None) for a in entities]
    assert names.count('fast_lio_params_file') == 1
    (method,) = [a for a in entities if getattr(a, 'name', None) == 'method']
    assert 'external | fast_lio' in method.description
