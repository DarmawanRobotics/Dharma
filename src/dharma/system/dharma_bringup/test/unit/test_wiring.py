"""The package parameters derived from the robot description (no ROS)."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from dharma_bringup import bringup, wiring
from dharma_utils.config import dotted, entries
from dharma_utils.plugins import entry_points

ament = pytest.importorskip('ament_index_python.packages')
BringupError = bringup.BringupError
CONFIG = Path(__file__).resolve().parents[1] / 'product' / 'config'
DATA = Path(__file__).resolve().parent / 'data'
# What an estimator publishes: its preset writes it, the stub product writes it for stub shares.
OUTPUTS = ('mode', 'topic', 'rate_hz', 'world_frame', 'body_frame', 'cloud_topic')


def preset_data() -> dict:
    share = ament.get_package_share_directory('dharma_odometry')
    return bringup.load_params(str(Path(share) / 'config' / 'presets' / 'fast_lio.yaml'))


def described(tmp_path, robot: dict | Path, preset: dict | None):
    """Return (profile, sensors, Preset or None) of a robot file merged with a preset."""
    if isinstance(robot, Path):
        robot = bringup.load_params(str(robot))
    data = wiring.robot_with_preset(robot, preset) if preset else robot
    path = tmp_path / 'effective.yaml'
    path.write_text(yaml.safe_dump(data))
    profile, sensors = bringup.robot_description(str(path))
    return profile, sensors, wiring.read_preset(preset) if preset else None


def derive(tmp_path, robot, preset=None) -> wiring.Wiring:
    return wiring.derive(*described(tmp_path, robot, preset))


def node(out: wiring.Wiring, name: str) -> dict:
    return dotted(out.params.get(name, {}).get('ros__parameters', {}))


def shipped() -> dict:
    """Return the stub product's robot file as the template ships it: no estimator outputs."""
    data = bringup.load_params(str(CONFIG / 'robot.yaml'))
    odometry = data['/**']['ros__parameters']['robot']['odometry']
    for key in OUTPUTS:
        odometry.pop(key, None)
    return data


def test_the_preset_writes_what_the_product_file_restates(tmp_path):
    # The stub product writes the preset's outputs for stub shares: they must stay equal.
    product = bringup.robot_description(str(CONFIG / 'robot.yaml'))[0].odometry
    preset = described(tmp_path, shipped(), preset_data())[0].odometry
    assert [getattr(product, k) for k in OUTPUTS] == [getattr(preset, k) for k in OUTPUTS]


def test_todays_robot_gives_todays_values(tmp_path):
    out = derive(tmp_path, shipped(), preset_data())
    assert out.sensor_topics == ['/livox/lidar:5.0', '/Odometry:8.0']
    assert out.sensor_rules == ['sensor:/livox/lidar=0.5', 'sensor:/Odometry=0.5']
    assert out.sensor_relays == ['/livox/lidar=perception/cloud_preview']  # not the cloud
    assert node(out, 'odometry_gate') == {'imu_topic': '/livox/imu'}
    assert node(out, 'odometry_monitor_node') == {
        'odom_topic': '/Odometry',
        'imu_topic': '/livox/imu',
    }
    assert node(out, 'localization_node') == {
        'lio_odom_frame': 'camera_init',
        'lio_body_frame': 'body',
        'imu_frame': 'livox_imu_frame',
        'leveling.imu_topic': '/livox/imu',
        'scan_match.cloud_topic': '/cloud_registered_body',
    }
    assert node(out, 'grid_mapper_node') == {'cloud_topic': '/cloud_registered_body'}
    assert node(out, 'fastlio_mapping_node') == {
        'common.lid_topic': '/livox/lidar',
        'common.imu_topic': '/livox/imu',
    }
    assert node(out, 'lidar_sector_node') == {
        'input.type': 'livox_custom',
        'input.livox_topic': '/livox/lidar',
        'input.frame': 'livox_frame',
        'memory.lower_fov_deg': -7.0,
    }
    assert out.odometry_arguments == {}
    assert out.tf_edges == ['camera_init->body']  # health: the estimator keeps publishing


def console_names() -> dict[str, set[str]]:
    names: dict[str, set[str]] = {}
    for point in entry_points('dharma.console'):
        for item in point.load()()['nodes']:
            known = {e.name for cls, prefix in item['configs'] for e in entries(cls, prefix)}
            names.setdefault(item['node'], set()).update(known)
    return names


def test_every_derived_key_exists_in_its_package(tmp_path):
    out = derive(tmp_path, shipped(), preset_data())
    ouster = derive(tmp_path, DATA / 'ouster1.yaml')
    known = console_names()
    share = ament.get_package_share_directory('dharma_odometry')
    fast_lio = bringup.load_params(str(Path(share) / 'config' / 'estimators' / 'fast_lio.yaml'))
    section = next(v for k, v in fast_lio.items() if k.split('/')[-1] == 'fastlio_mapping_node')
    known['fastlio_mapping_node'] = set(dotted(section['ros__parameters']))
    scan = derive(tmp_path, ouster_with(type='laserscan', topic='/scan'))
    for result in (out, ouster, scan):
        for name in result.params:
            assert name in known, name
            assert set(node(result, name)) <= known[name], name


def test_an_external_estimator_is_wired_from_the_robot_file(tmp_path):
    out = derive(tmp_path, DATA / 'ouster1.yaml')
    assert out.sensor_topics == ['/ouster/points:5.0', '/lio/odometry:8.0']
    assert node(out, 'localization_node')['imu_frame'] == 'os_imu'
    assert node(out, 'localization_node')['lio_odom_frame'] == 'lio_init'
    assert node(out, 'grid_mapper_node') == {'cloud_topic': '/lio/cloud_body'}
    assert node(out, 'lidar_sector_node') == {
        'input.type': 'pointcloud2',
        'input.pointcloud_topic': '/ouster/points',
        'input.frame': 'os_lidar',
        'memory.lower_fov_deg': -22.5,
    }
    assert 'fastlio_mapping_node' not in out.params
    assert out.tf_edges == ['lio_init->lio_body']
    data = bringup.load_params(str(DATA / 'ouster1.yaml'))
    data['/**']['ros__parameters']['robot']['odometry']['mode'] = 'topic'
    assert derive(tmp_path, data).tf_edges == []  # odometry by topic: no estimator TF to watch


def robot(**changes) -> dict:
    data = shipped()
    params = data['/**']['ros__parameters']['robot']
    for key, value in changes.items():
        section, _, field = key.partition('__')
        params[section][field] = value
    return data


def test_a_robot_without_a_lidar_is_refused(tmp_path):
    # More than one stops robot_description; none leaves perception without its input.
    data = robot(sensors__lidars=[''], odometry__lidars=[''], odometry__method='')
    del data['/**']['ros__parameters']['robot']['sensors']['lidar']
    with pytest.raises(BringupError, match=r'robot\.sensors\.lidars lists no LiDAR'):
        wiring.check(*described(tmp_path, data, None))


def test_no_imu_turns_off_what_needs_one(tmp_path):
    data = robot(sensors__imus=[''], odometry__imu='', odometry__method='')
    del data['/**']['ros__parameters']['robot']['sensors']['imu']
    out = derive(tmp_path, data)
    assert out.odometry_arguments == {'wait_still': 'false'}
    assert node(out, 'localization_node')['leveling.enabled'] is False
    assert node(out, 'odometry_monitor_node')['imu_topic'] == ''
    assert 'odometry_gate' not in out.params
    with pytest.raises(BringupError, match=r'robot\.odometry\.imu'):
        wiring.check(*described(tmp_path, robot(odometry__imu=''), preset_data()))


def test_preset_mismatches_stop_the_launch(tmp_path):
    none = robot(odometry__lidars=[''])  # FAST-LIO reads one
    with pytest.raises(BringupError, match=r'robot\.odometry\.lidars names 0'):
        wiring.check(*described(tmp_path, none, preset_data()))
    cloud = robot()
    cloud['/**']['ros__parameters']['robot']['sensors']['lidar']['main']['type'] = 'pointcloud2'
    with pytest.raises(BringupError, match='livox_custom'):
        wiring.check(*described(tmp_path, cloud, preset_data()))
    tuned = cloud['/**']['ros__parameters']['robot']['odometry']
    tuned['params_file'] = 'my_robot/config/fast_lio_points.yaml'
    profile, sensors, preset = described(tmp_path, cloud, preset_data())
    wiring.check(profile, sensors, preset)
    assert wiring.derive(profile, sensors, preset).odometry_arguments == {
        'fast_lio_params_file': 'my_robot/config/fast_lio_points.yaml'
    }


def test_unsynchronised_lidar_and_unwatched_odometry(tmp_path):
    data = robot()
    data['/**']['ros__parameters']['robot']['sensors']['lidar']['main']['stamp'] = 'arrival'
    out = derive(tmp_path, data)  # no preset: the odometry topic and rate are not written
    assert out.sensor_topics == ['/livox/lidar:5.0:0']
    assert out.sensor_rules == ['sensor:/livox/lidar=0.5']
    assert node(out, 'odometry_monitor_node')['odom_topic'] == '/robot/odom'  # the driver's
    assert any('robot.odometry.rate_hz' in w and '/robot/odom' in w for w in out.warnings)


def test_external_odometry_watches_the_driver_odometry(tmp_path):
    # robot.odometry.topic empty means the driver's odometry: health watches that topic.
    out = derive(tmp_path, robot(odometry__method='', odometry__rate_hz=50.0))
    assert out.sensor_topics == ['/livox/lidar:5.0', '/robot/odom:40.0']
    assert out.sensor_rules == ['sensor:/livox/lidar=0.5', 'sensor:/robot/odom=0.5']
    assert out.warnings == []
    # the monitor watches it too: without odom_topic it reported "odometry lost" (an error)
    assert node(out, 'odometry_monitor_node')['odom_topic'] == '/robot/odom'
    unwatched = derive(tmp_path, robot(odometry__method=''))  # no rate: a warning, not silence
    assert unwatched.sensor_topics == ['/livox/lidar:5.0']
    assert [w for w in unwatched.warnings if 'robot.odometry.rate_hz' in w]
    none = robot(odometry__method='', odometry__rate_hz=50.0, driver__odom_topic='')
    assert [w for w in derive(tmp_path, none).warnings if 'robot.odometry.topic' in w]


def test_the_cloud_falls_back_to_the_first_pointcloud2_lidar(tmp_path):
    data = bringup.load_params(str(DATA / 'ouster1.yaml'))
    data['/**']['ros__parameters']['robot']['odometry']['cloud_topic'] = ''
    out = derive(tmp_path, data)
    assert node(out, 'grid_mapper_node') == {'cloud_topic': '/ouster/points'}


def test_the_robot_file_wins_over_the_preset():
    data = robot(odometry__topic='/my/odom')
    merged = wiring.robot_with_preset(data, preset_data())
    odometry = merged['/**']['ros__parameters']['robot']['odometry']
    assert (odometry['topic'], odometry['world_frame']) == ('/my/odom', 'camera_init')
    assert set(merged) == {'/**'}
    nodes = wiring.preset_nodes(preset_data())  # 'node' or '/**/node'
    assert {name.split('/')[-1] for name in nodes} == {'odometry_monitor_node'}


def test_a_broken_preset_is_named():
    data = preset_data()
    del data['preset']['ros__parameters']['lidar_param']
    with pytest.raises(BringupError, match='lidar_param'):
        wiring.read_preset(data)


def test_unite_keeps_the_product_entry():
    def key(entry: str) -> str:
        return entry.partition(':')[0]

    product = ['/livox/lidar:2.0', '/extra:1.0']
    derived = ['/livox/lidar:5.0', '/Odometry:8.0']
    assert wiring.unite(product, derived, key) == [
        '/livox/lidar:2.0',
        '/extra:1.0',
        '/Odometry:8.0',
    ]


def test_health_reads_the_lidar_from_perceptions_preview_unless_the_product_says(tmp_path):
    out = derive(tmp_path, DATA / 'ouster1.yaml')
    assert out.sensor_relays == ['/ouster/points=perception/cloud_preview']
    _, _, relays = wiring.health_lists({}, {}, out)
    assert relays == ['/ouster/points=perception/cloud_preview']
    own = {'relays': ['/ouster/points=/ouster/points', '']}  # the old way: the cloud itself
    assert wiring.health_lists(own, {}, out)[2] == ['/ouster/points=/ouster/points']


def test_wildcard_node_sections_count_as_the_node(tmp_path):
    # Presets and stack files may key a node '/**/<node>' (runs under any namespace) or '/<node>'.
    restart = {'ros__parameters': {'restart': {'at_origin': True}}}
    preset = {'/**/odometry_monitor_node': restart}
    assert wiring.preset_nodes(preset) == {'odometry_monitor_node': restart}
    derived = {'grid_mapper_node': {'ros__parameters': {'cloud_topic': '/derived'}}}
    stack = {'/**/grid_mapper_node': {'ros__parameters': {'cloud_topic': '/mine'}}}
    assert wiring.overridden(derived, stack) == ['grid_mapper_node cloud_topic']
    assert bringup.unknown_sections(stack, ['/grid_mapper_node']) == []
    first, second = tmp_path / 'a.yaml', tmp_path / 'b.yaml'
    first.write_text(yaml.safe_dump({'grid_mapper_node': {'ros__parameters': {'a': 1, 'b': 1}}}))
    second.write_text(yaml.safe_dump({'/grid_mapper_node': {'ros__parameters': {'b': 2}}}))
    merged = bringup.merge_files([str(first), str(second)])
    assert merged == {'grid_mapper_node': {'ros__parameters': {'a': 1, 'b': 2}}}


def ouster_with(**lidar) -> dict:
    """Return the Ouster robot file (external estimator) with its LiDAR changed."""
    data = bringup.load_params(str(DATA / 'ouster1.yaml'))
    robot = data['/**']['ros__parameters']['robot']
    robot['sensors']['lidar'][robot['sensors']['lidars'][0]].update(lidar)
    return data


def test_a_laserscan_reaches_perception_with_one_point_per_ray(tmp_path):
    out = derive(tmp_path, ouster_with(type='laserscan', topic='/scan'))
    perception = node(out, 'lidar_sector_node')
    assert perception['input.type'] == 'laserscan'
    assert perception['input.pointcloud_topic'] == '/scan'  # the laserscan adapter reads it
    assert (perception['front.k'], perception['safety.k']) == (1, 1)  # perception refuses k 2
    assert 'front.k' not in node(derive(tmp_path, ouster_with()), 'lidar_sector_node')


def test_a_lidar_type_perception_cannot_read_stops_the_launch(tmp_path):
    for kind in ('velodyne', 'livox'):  # livox: perception's alias, wired as a PointCloud2
        with pytest.raises(BringupError, match=r'type is .*pointcloud2, livox_custom, laserscan'):
            wiring.check(*described(tmp_path, ouster_with(type=kind), None))
    for kind in ('pointcloud2', 'livox_custom', 'laserscan'):
        wiring.check(*described(tmp_path, ouster_with(type=kind), None))


def test_what_a_method_publishes_goes_under_the_robot_file():
    published = wiring.under_robot(None, {'topic': '/lio/odom', 'world_frame': 'lio_init'})
    assert wiring.under_robot(None, {}) is None
    assert wiring.under_robot({'preset': {}}, {'topic': '/x'}) == {'preset': {}}
    robot = {'/**': {'ros__parameters': {'robot': {'odometry': {'topic': '/mine'}}}}}
    merged = wiring.robot_with_preset(robot, published)
    assert merged['/**']['ros__parameters']['robot']['odometry'] == {
        'topic': '/mine',  # the robot file wins
        'world_frame': 'lio_init',
    }


def test_no_odometry_topic_anywhere_leaves_the_monitor_without_one(tmp_path):
    out = derive(
        tmp_path, robot(odometry__method='', odometry__rate_hz=50.0, driver__odom_topic='')
    )
    assert 'odom_topic' not in node(out, 'odometry_monitor_node')
