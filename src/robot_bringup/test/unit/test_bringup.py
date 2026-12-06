"""Argument validation and parameter files (no ROS)."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from robot_bringup import bringup

BringupError = bringup.BringupError

CONFIG = Path(__file__).resolve().parents[2] / 'config'
DATA = Path(__file__).resolve().parent / 'data'


def write(path: Path, data) -> str:
    path.write_text(yaml.safe_dump(data))
    return str(path)


def test_truthy():
    assert all(bringup.truthy(v) for v in ('1', 'true', 'Yes', ' on '))
    assert not any(bringup.truthy(v) for v in ('', '0', 'false', 'off', 'maybe'))


def test_namespace():
    assert bringup.resolve_namespace('/robot/') == 'robot'
    assert bringup.resolve_namespace('fleet/r1') == 'fleet/r1'
    assert bringup.resolve_namespace('') == bringup.DEFAULT_ROBOT_NS
    for bad in ('1robot', 'ro bot', 'a//b', 'r-1'):
        with pytest.raises(BringupError, match='robot_ns'):
            bringup.resolve_namespace(bad)


def test_odometry_and_site():
    assert bringup.resolve_odometry('', 'fast_lio') == 'fast_lio'  # robot.odometry.method
    assert bringup.resolve_odometry('', '') == 'external'  # the robot file starts no estimator
    assert bringup.resolve_odometry('', None) == 'fast_lio'  # no method in the file: as before
    assert bringup.resolve_odometry(' Leg_Kilo ', '') == 'leg_kilo'  # the argument wins
    with pytest.raises(BringupError, match='odometry:='):
        bringup.resolve_odometry('slam', '')
    with pytest.raises(BringupError, match=r'robot\.odometry\.method'):
        bringup.resolve_odometry('', 'slam')
    assert bringup.resolve_site(' lobby_2 ') == 'lobby_2'
    assert bringup.resolve_site('') == ''
    with pytest.raises(BringupError, match='site'):
        bringup.resolve_site('../etc')


def test_driver():
    assert bringup.resolve_driver('') is None
    assert bringup.resolve_driver('my_driver') == ('my_driver', 'bringup.launch.py')
    assert bringup.resolve_driver('my_driver/robot.launch.xml') == (
        'my_driver',
        'robot.launch.xml',
    )
    for bad in ('my driver', 'pkg/../x.launch.py', 'pkg/file.py', '/abs/path.launch.py'):
        with pytest.raises(BringupError, match='robot_driver'):
            bringup.resolve_driver(bad)


def test_existing_file(tmp_path):
    assert bringup.existing_file('params_file', '  ') == ''
    path = write(tmp_path / 'p.yaml', {})
    assert bringup.existing_file('params_file', path) == path
    with pytest.raises(BringupError, match='params_file'):
        bringup.existing_file('params_file', str(tmp_path / 'missing.yaml'))


def test_load_params_rejects_broken_files(tmp_path):
    bad = tmp_path / 'bad.yaml'
    bad.write_text('a: [1, 2')
    with pytest.raises(BringupError):
        bringup.load_params(str(bad))
    with pytest.raises(BringupError, match='mapping'):
        bringup.load_params(write(tmp_path / 'list.yaml', [1, 2]))
    with pytest.raises(BringupError, match='ros__parameters'):
        bringup.load_params(write(tmp_path / 'flat.yaml', {'node': {'a': 1}}))


def test_shipped_robot_profile_is_valid():
    profile, _ = bringup.robot_description(str(CONFIG / 'robot.yaml'))
    assert profile.kinematics == 'omni'
    assert profile.frames.base == 'base_link'


def test_shipped_robot_file_describes_one_lidar():
    profile, sensors = bringup.robot_description(str(CONFIG / 'robot.yaml'))
    assert [name for name, _ in sensors.lidars] == ['main']
    assert sensors.lidar('main').topic == '/livox/lidar'
    assert [name for name, _ in sensors.imus] == ['main']
    assert profile.odometry.lidars == ('main',)
    assert profile.odometry.imu == 'main'
    assert profile.odometry.method == 'fast_lio'


# name -> (lidars, adapter, frame policy, estimator, driver namespace, cmd_vel, command type)
EXAMPLES = {
    'airy2': (
        ['front', 'rear'],
        'pointcloud2',
        'check',
        'fast_lio',
        'robot',
        '/robot/cmd_vel',
        'twist',
    ),
    'livox3': (
        ['front', 'left', 'right'],
        'livox_custom',
        'override',
        'fast_lio',
        '',
        '/cmd_vel',
        'twist_stamped',
    ),
    'ouster1': (['main'], 'pointcloud2', 'check', '', 'robot', '/robot/cmd_vel', 'twist'),
}


@pytest.mark.parametrize('name', sorted(EXAMPLES))
def test_example_robots_are_read_as_written(name):
    lidars, adapter, policy, method, namespace, cmd_vel, cmd_type = EXAMPLES[name]
    profile, sensors = bringup.robot_description(str(DATA / f'{name}.yaml'))
    assert profile.name == name
    assert [n for n, _ in sensors.lidars] == lidars
    assert {(lidar.type, lidar.frame_policy) for _, lidar in sensors.lidars} == {(adapter, policy)}
    assert len({lidar.topic for _, lidar in sensors.lidars}) == len(lidars)  # one topic each
    assert len({lidar.frame for _, lidar in sensors.lidars}) == len(lidars)
    assert profile.odometry.method == method
    assert profile.odometry.lidars == (lidars[0],)
    assert profile.odometry.imu == next(n for n, _ in sensors.imus)
    assert profile.driver.namespace == namespace
    assert profile.driver.topic('cmd_vel') == cmd_vel
    assert profile.driver.cmd_vel_type == cmd_type


def test_example_robots_write_what_the_estimator_publishes_only_without_a_preset():
    ouster, _ = bringup.robot_description(str(DATA / 'ouster1.yaml'))
    assert (ouster.odometry.topic, ouster.odometry.urdf_frame) == ('/lio/odometry', 'os_imu')
    livox, _ = bringup.robot_description(str(DATA / 'livox3.yaml'))
    assert (livox.driver.topic('odom'), livox.driver.topic('battery')) == ('/wheel/odom', '')


def profile_file(tmp_path, robot: dict, **sections) -> str:
    data = {'/**': {'ros__parameters': {'robot': robot}}, **sections}
    return write(tmp_path / 'robot.yaml', data)


MEASURED = (
    'robot.base_height',
    'robot.footprint.front',
    'robot.footprint.rear',
    'robot.footprint.half_width',
    'robot.limits.max_vx',
    'robot.limits.max_vy',
    'robot.limits.max_wz',
    'robot.limits.max_accel',
    'robot.limits.max_decel',
    'robot.limits.max_yaw_accel',
    'robot.limits.reaction_time',
)


def shipped_robot() -> dict:
    return bringup.load_params(str(CONFIG / 'robot.yaml'))['/**']['ros__parameters']['robot']


def test_an_empty_robot_file_stops_the_launch_naming_every_measured_field(tmp_path):
    empty = tmp_path / 'empty.yaml'
    empty.write_text('')
    for path in (str(empty), write(tmp_path / 'r.yaml', {'/**': {'ros__parameters': {}}})):
        with pytest.raises(BringupError, match='measured') as error:
            bringup.robot_description(path)
        for name in MEASURED:
            assert name in str(error.value), name


def test_one_missing_measured_field_is_named(tmp_path):
    robot = shipped_robot()
    del robot['limits']['max_decel']
    with pytest.raises(BringupError, match='measured') as error:
        bringup.robot_description(profile_file(tmp_path, robot))
    named = [name for name in MEASURED if name in str(error.value)]
    assert named == ['robot.limits.max_decel']


def test_the_other_fields_take_their_default(tmp_path):
    robot = shipped_robot()
    for key in ('name', 'frames'):
        robot.pop(key, None)
    profile, _ = bringup.robot_description(profile_file(tmp_path, robot))
    assert profile.frames.base == 'base_link'


def test_robot_profile_errors(tmp_path):
    with pytest.raises(BringupError, match=r'footprint\.frnt'):
        bringup.robot_description(profile_file(tmp_path, {'footprint': {'frnt': 0.3}}))
    with pytest.raises(BringupError, match='max_vx'):
        bringup.robot_description(profile_file(tmp_path, {'limits': {'max_vx': -1.0}}))
    with pytest.raises(BringupError, match='max_vy'):
        bringup.robot_description(profile_file(tmp_path, {'kinematics': 'diff'}))


def one_lidar(**odometry) -> dict:
    lidar = {'main': {'topic': '/points', 'frame': 'lidar'}}
    sensors = {'lidars': ['main'], 'lidar': lidar}
    return {**shipped_robot(), 'sensors': sensors, 'odometry': odometry}


def test_robot_description_errors(tmp_path):
    unlisted = one_lidar()
    unlisted['sensors']['lidar']['rear'] = {'topic': '/b', 'frame': 'rear'}
    with pytest.raises(BringupError, match=r'robot\.sensors\.lidar\.rear\.topic'):
        bringup.robot_description(profile_file(tmp_path, unlisted))
    typo = one_lidar()
    typo['sensors']['lidar']['main']['rate'] = 10.0
    with pytest.raises(BringupError, match=r'robot\.sensors\.lidar\.main\.rate'):
        bringup.robot_description(profile_file(tmp_path, typo))
    with pytest.raises(BringupError, match="'rear'"):
        bringup.robot_description(profile_file(tmp_path, one_lidar(lidars=['rear'])))
    with pytest.raises(BringupError, match=r'robot\.sensors\.lidar\.main\.frame'):
        missing = one_lidar()
        del missing['sensors']['lidar']['main']['frame']
        bringup.robot_description(profile_file(tmp_path, missing))


def test_robot_file_holds_only_the_shared_and_bringup_sections(tmp_path):
    bringup_section = {'ros__parameters': {'urdf': ''}}
    path = profile_file(tmp_path, one_lidar(), bringup=bringup_section)
    assert bringup.robot_description(path)[1].lidar('main').frame == 'lidar'
    planner = {'ros__parameters': {'x': 1}}
    with pytest.raises(BringupError, match='planner_node'):
        bringup.robot_description(profile_file(tmp_path, one_lidar(), planner_node=planner))


def test_unused_bringup_names_the_set_keys_of_the_section():
    section = {'urdf': 'u', 'launch': ['a/b.launch.py'], 'run': ['']}
    data = {'/**': {'ros__parameters': {}}, 'bringup': {'ros__parameters': section}}
    assert bringup.unused_bringup(data) == ['launch', 'urdf']  # run [""]: none
    assert bringup.unused_bringup({'/**': {'ros__parameters': {}}}) == []


def test_example_robot_bringup_sections_are_reported_unused():
    data = bringup.load_params(str(DATA / 'airy2.yaml'))
    assert bringup.unused_bringup(data) == ['launch', 'run', 'urdf']


@pytest.mark.parametrize(
    ('section', 'named'),
    [
        ({'drivers': ['a']}, r'bringup\.drivers'),
        ({'run': {'lidar': 'x'}}, r'bringup\.run'),
        ({'launch': 'a/b.launch.py'}, r'bringup\.launch'),
        ({'launch': ['a', 3]}, r'bringup\.launch'),
        ({'urdf': ['a.urdf']}, r'bringup\.urdf'),
    ],
)
def test_robot_file_bringup_section_is_checked(tmp_path, section, named):
    path = profile_file(tmp_path, one_lidar(), bringup={'ros__parameters': section})
    with pytest.raises(BringupError, match=named):
        bringup.robot_description(path)


def test_robot_file_bringup_section_takes_the_template_empties(tmp_path):
    section = {'urdf': '', 'launch': [''], 'run': ['']}
    path = profile_file(tmp_path, one_lidar(), bringup={'ros__parameters': section})
    assert bringup.robot_description(path)[1].lidar('main').frame == 'lidar'


NS = 'the robot file says robot.driver.namespace "{}", the launch uses robot_ns:={}'
ODOM = 'the robot file says robot.odometry.method "{}", the launch uses odometry:={}'
TOPIC = 'the robot file says robot.driver.{}_topic "{}", the launch uses {}'
STAMPED = 'the robot file says robot.driver.cmd_vel_type "twist_stamped", the mux publishes twist'


def topics(described: str, used: str) -> list[str]:
    names = ('cmd_vel', 'odom', 'battery')
    return [TOPIC.format(n, f'{described}/{n}', f'{used}/{n}') for n in names]


@pytest.mark.parametrize(
    ('name', 'robot_ns', 'odometry', 'expected'),
    [
        ('airy2', 'robot', 'fast_lio', []),
        (
            'livox3',
            'robot',
            'fast_lio',
            [
                NS.format('', 'robot'),
                TOPIC.format('cmd_vel', '/cmd_vel', '/robot/cmd_vel'),
                TOPIC.format('odom', '/wheel/odom', '/robot/odom'),
                TOPIC.format('battery', '', '/robot/battery'),
                STAMPED,
            ],
        ),
        ('ouster1', 'robot', 'fast_lio', [ODOM.format('', 'fast_lio')]),
        ('ouster1', 'robot', 'external', []),  # empty: the bringup starts no estimator
        (
            'airy2',
            'fleet/r1',
            'leg_kilo',
            [
                NS.format('robot', 'fleet/r1'),
                *topics('/robot', '/fleet/r1'),
                ODOM.format('fast_lio', 'leg_kilo'),
            ],
        ),
        ('ouster1', 'robot', None, []),  # sim: the simulator is the odometry
    ],
)
def test_description_conflicts_with_the_launch(name, robot_ns, odometry, expected):
    profile, _ = bringup.robot_description(str(DATA / f'{name}.yaml'))
    assert bringup.description_conflicts(profile, robot_ns, odometry) == expected


def test_flatten_and_merge():
    nested = {'a': {'b': 1, 'c': {'d': 2}}, 'e': 3}
    assert bringup.flatten(nested) == {'a.b': 1, 'a.c.d': 2, 'e': 3}
    base = {'n': {'ros__parameters': {'a': 1, 'l': [1, 2], 's': {'x': 1, 'y': 2}}}}
    extra = {'n': {'ros__parameters': {'l': [3], 's': {'y': 5}}}, 'm': {'ros__parameters': {}}}
    merged = bringup.merge(base, extra)
    assert merged['n']['ros__parameters'] == {'a': 1, 'l': [3], 's': {'x': 1, 'y': 5}}
    assert 'm' in merged
    assert base['n']['ros__parameters']['l'] == [1, 2]  # inputs untouched


def test_merge_files_later_wins(tmp_path):
    first = write(tmp_path / 'a.yaml', {'n': {'ros__parameters': {'a': 1, 'b': 1}}})
    second = write(tmp_path / 'b.yaml', {'n': {'ros__parameters': {'b': 2}}})
    assert bringup.merge_files([first, '', second]) == {'n': {'ros__parameters': {'a': 1, 'b': 2}}}


def test_expected_nodes_keep_listed_ones():
    data = {'h': {'ros__parameters': {'nodes': {'expected': ['', '/driver']}, 'x': 1}}}
    out = bringup.with_expected_nodes(data, 'h', ['/b', '/a'])
    assert out['h']['ros__parameters'] == {'nodes': {'expected': ['/a', '/b', '/driver']}, 'x': 1}
    assert bringup.with_expected_nodes({}, 'h', ['/a'])['h']['ros__parameters'] == {
        'nodes': {'expected': ['/a']}
    }


def test_sensor_topic_is_added_once():
    data = {'h': {'ros__parameters': {'sensors': {'topics': ['/a:5.0']}, 'x': 1}}}
    out = bringup.with_sensor_topic(data, 'h', '/b:0.5:0')
    assert out['h']['ros__parameters'] == {'sensors': {'topics': ['/a:5.0', '/b:0.5:0']}, 'x': 1}
    assert bringup.with_sensor_topic(out, 'h', '/b:1.0') == out  # a listed topic keeps its rate
    assert data['h']['ros__parameters']['sensors']['topics'] == ['/a:5.0']  # input untouched


def test_sensor_topic_keeps_the_package_defaults():
    data = {'h': {'ros__parameters': {'nodes': {'expected': ['/a']}}}}
    out = bringup.with_sensor_topic(data, 'h', '/b:0.5:0', defaults=['/lidar:5.0', '/odom:8.0'])
    topics = out['h']['ros__parameters']['sensors']['topics']
    assert topics == ['/lidar:5.0', '/odom:8.0', '/b:0.5:0']  # not only the battery


def test_unknown_sections():
    data = {'/**': {}, 'planner_node': {}, '/planer_node': {}}
    assert bringup.unknown_sections(data, ['/planner_node']) == ['/planer_node']


def test_shared_parameters_besides_the_robot_profile():
    data = {
        '/**': {'ros__parameters': {'robot': {'name': 'r'}, 'sites_dir': '/s', 'a': {'b': 1}}},
        'planner_node': {'ros__parameters': {'x': 1}},
    }
    assert bringup.shared_parameters(data) == ['a.b', 'sites_dir']
    assert bringup.shared_parameters({'planner_node': {'ros__parameters': {}}}) == []


def test_write_params_round_trip(tmp_path):
    data = {'n': {'ros__parameters': {'a': [1.0, 2.0], 's': 'x'}}}
    path = bringup.write_params(data, str(tmp_path))
    assert Path(path).parent == tmp_path
    assert bringup.load_params(path) == data


def test_shipped_override_files_are_valid():
    for name in ('stack.yaml', 'sim.yaml'):
        assert bringup.load_params(str(CONFIG / name))


def test_route_loader_gets_the_sites_dir():
    data = {'path_loader_node': {'ros__parameters': {'route': 'loop.csv'}}}
    out = bringup.with_sites_dir(data, 'path_loader_node', '/sites')
    assert out['path_loader_node']['ros__parameters'] == {
        'route': 'loop.csv',
        'sites_dir': '/sites',
    }
    assert bringup.with_sites_dir(data, 'path_loader_node', '') is data
