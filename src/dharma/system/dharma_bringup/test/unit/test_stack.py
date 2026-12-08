"""The stack composition: package launches, arguments, node names (no ROS)."""

from __future__ import annotations

from dataclasses import fields
from pathlib import Path
import xml.etree.ElementTree as ET

from dharma_bringup import stack

CONTRACT = {'params_file', 'robot_params', 'use_sim_time', 'log_level'}


def options(**kwargs) -> stack.Options:
    return stack.Options(robot_params='/r.yaml', params_file='/p.yaml', **kwargs)


def by_package(includes) -> dict:
    return {i.package: i for i in includes}


def test_every_component_in_order():
    packages = [i.package for i in stack.compose(options())]
    assert packages == [
        'dharma_odometry',
        'dharma_localization',
        'dharma_perception',
        'dharma_mapping',
        'dharma_navigation',
        'dharma_control',
        'dharma_health',
    ]
    assert 'dharma_health' not in by_package(stack.compose(options(health=False)))


def test_contract_arguments_reach_every_launch():
    o = options(use_sim_time='true', log_level='debug')
    for include in stack.compose(o):
        assert include.launch_file.endswith('.launch.py')
        assert include.arguments['params_file'] == '/p.yaml'
        assert include.arguments['robot_params'] == '/r.yaml'
        assert include.arguments['use_sim_time'] == 'true'
        assert include.arguments['log_level'] == 'debug'


def test_empty_arguments_are_never_passed():
    for include in stack.compose(options()):
        assert 'use_sim_time' not in include.arguments
        assert all(str(v).strip() for v in include.arguments.values())
    mapping = by_package(stack.compose(options()))['dharma_mapping'].arguments
    assert 'site' not in mapping
    assert 'sites_dir' not in mapping
    assert 'start_mapping' not in mapping  # the parameter files decide


def test_driver_topics():
    wired = stack.Wired('/lite3/cmd_vel', '/lite3/odom', '/lite3/battery')
    includes = by_package(stack.compose(options(robot_ns='lite3'), wired))
    assert includes['dharma_odometry'].arguments['leg_odom_topic'] == '/lite3/odom'
    nav = includes['dharma_navigation'].arguments
    assert (nav['battery_topic'], nav['odom_topic']) == ('/lite3/battery', '/lite3/odom')
    # the control mux is the only publisher of the driver's cmd_vel
    assert includes['dharma_control'].arguments['cmd_vel_topic'] == '/lite3/cmd_vel'
    assert stack.battery_health(wired) == '/lite3/battery:0.5:0'


def test_driver_without_namespace_or_battery():
    wired = stack.Wired(cmd_vel_topic='/cmd_vel', odom_topic='/wheel/odom', battery_topic='')
    includes = by_package(stack.compose(options(robot_ns=''), wired))
    assert includes['dharma_odometry'].arguments['leg_odom_topic'] == '/wheel/odom'
    nav = includes['dharma_navigation'].arguments
    assert nav['odom_topic'] == '/wheel/odom'
    # navigation remaps its 'battery' to battery_topic; left out, it would read /battery
    assert nav['battery_topic'] == '/_none/battery'
    assert includes['dharma_control'].arguments['cmd_vel_topic'] == '/cmd_vel'
    assert stack.battery_health(wired) == ''


def test_a_driver_without_odometry_gives_navigation_a_topic_nobody_publishes():
    includes = by_package(stack.compose(options(), stack.Wired(odom_topic='')))
    assert includes['dharma_navigation'].arguments['odom_topic'] == '/_none/odom'
    assert 'leg_odom_topic' not in includes['dharma_odometry'].arguments  # the speed test is off


def test_the_robot_file_gives_the_estimator_arguments():
    wired = stack.Wired(odometry_arguments=(('wait_still', 'false'),))
    odometry = by_package(stack.compose(options(), wired))['dharma_odometry'].arguments
    assert odometry['wait_still'] == 'false'


def test_include_has_package_file_and_arguments_only():
    """A package launch gets its arguments; a remapping would hide a topic from its README."""
    assert [f.name for f in fields(stack.Include)] == ['package', 'launch_file', 'arguments']


def test_mapping_site_and_odometry():
    o = options(odometry='fast_lio', site='lobby', sites_dir='/s', start_mapping=True)
    includes = by_package(stack.compose(o))
    odometry = includes['dharma_odometry'].arguments
    assert (odometry['method'], odometry['save_map']) == ('fast_lio', 'true')
    assert odometry['site_config'] == '/p.yaml'  # FAST-LIO overrides from the stack file
    mapping = includes['dharma_mapping'].arguments
    assert (mapping['sites_dir'], mapping['site'], mapping['start_mapping']) == (
        '/s',
        'lobby',
        'true',
    )
    assert includes['dharma_localization'].arguments['sites_dir'] == '/s'


def test_perception_fiducials():
    perception = by_package(stack.compose(options(fiducials=False, camera_image='/c/img')))
    args = perception['dharma_perception'].arguments
    assert args['fiducials'] == 'false'
    assert args['camera_image'] == '/c/img'
    assert 'camera_info' not in args


def test_default_fiducial_nodes():
    """With fiducials on, the stack's own detector runs unless a product picks apriltag_ros."""
    o = options(fiducials=True)
    perception = by_package(stack.compose(o))['dharma_perception'].arguments
    assert perception['fiducials_detector'] == 'aruco'
    names = stack.node_names(o)
    assert {'/apriltag_throttle', '/aruco_detector_node'} <= set(names)
    assert '/apriltag' not in names


def test_perception_apriltag_ros_detector():
    o = options(fiducials=True, fiducials_detector='apriltag')
    perception = by_package(stack.compose(o))['dharma_perception'].arguments
    assert perception['fiducials_detector'] == 'apriltag'
    names = stack.node_names(o)
    assert '/apriltag' in names and '/aruco_detector_node' not in names
    assert {'apriltag', 'aruco_detector_node'} <= set(stack.known_sections())


def test_sim_include():
    o = options(robot_ns='robot', site='mall_loop', sites_dir='/tmp/s', odometry='external')
    sim = stack.sim_include(o, world='', scenario='drift', rviz=True)
    assert (sim.package, sim.launch_file) == ('dharma_sim', 'sim.launch.py')
    assert CONTRACT - {'use_sim_time'} <= set(sim.arguments)
    assert sim.arguments['scenario'] == 'drift'
    assert sim.arguments['rviz'] == 'true'
    assert 'world' not in sim.arguments


def test_the_simulator_has_no_remaps_at_the_root():
    assert stack.sim_remaps('') == ()


def test_under_stack_ns_the_simulated_outputs_stay_absolute_like_a_real_robot():
    # The stack's consumers (mapping, health, the odometry monitor) read /Odometry,
    # /cloud_registered_body and /livox/imu, which a real robot publishes whatever the namespace.
    remaps = dict(stack.sim_remaps('fleet/r1', ('Odometry', '/lio/cloud', 'livox/imu')))
    assert remaps['Odometry'] == '/Odometry'
    assert remaps['livox/imu'] == '/livox/imu'
    assert '/lio/cloud' not in remaps  # already absolute
    # Only the outputs it is given: the bringup names no estimator output itself
    assert stack.sim_remaps('r1') == tuple((t, f'/{t}') for t in stack.RVIZ_ROBOT_TOPICS)


def test_health_watches_the_simulated_outputs_at_the_root():
    topics = ['Odometry:8.0', 'lio/cloud:5.0:1', '/livox/lidar:5.0', 'camera:2.0']
    assert stack.sim_sensor_topics(topics, ('Odometry', '/lio/cloud', 'livox/imu')) == [
        '/Odometry:8.0',
        '/lio/cloud:5.0:1',
        '/livox/lidar:5.0',
        'camera:2.0',
    ]


def test_under_stack_ns_rviz_reads_the_robot_topics_at_the_root():
    # The layout is relative: its stack topics follow RViz into stack_ns without a remap.
    remaps = dict(stack.sim_remaps('fleet/r1'))
    assert remaps['robot_description'] == '/robot_description'
    assert remaps['camera/camera/color/image_raw'] == '/camera/camera/color/image_raw'
    assert not [t for t in remaps if 'map' in t or 'pose' in t], remaps


def test_node_names():
    names = stack.node_names(options(odometry='fast_lio', fiducials=True))
    assert '/health_monitor_node' in names
    assert '/fastlio_mapping_node' in names
    assert {'/aruco_detector_node', '/apriltag_throttle'} <= set(names)
    assert names == sorted(names)
    external = stack.node_names(options(odometry='external', fiducials=False), sim=True)
    assert '/fastlio_mapping_node' not in external
    assert '/aruco_detector_node' not in external
    assert '/sim_robot_node' in external
    assert '/odometry_gate' not in external  # it exits once the IMU is still


def test_health_watches_the_battery_of_the_driver():
    """A driver that never publishes its battery is a health warning, not silence."""
    assert stack.battery_health(stack.Wired(battery_topic='/foo/battery')) == '/foo/battery:0.5:0'
    topic, min_hz, max_age = stack.battery_health(stack.Wired()).split(':')
    assert topic == '/robot/battery'  # dharma_utils.robot.Driver's defaults
    assert float(min_hz) > 0.0 and float(max_age) == 0.0


def test_the_manifest_declares_every_started_package():
    root = ET.parse(Path(__file__).resolve().parents[2] / 'package.xml').getroot()
    declared = {e.text for e in root.iter('exec_depend')}
    started = {package for package, _, _ in [*stack.COMPONENTS.values(), stack.SIM]}
    assert started - declared == set()


def test_docking_node_is_expected_only_with_docking():
    """Navigation starts docking_node only when asked; health then expects it, else not."""
    on, off = options(docking=True), options(docking=False)
    assert by_package(stack.compose(on))['dharma_navigation'].arguments['docking'] == 'true'
    assert by_package(stack.compose(off))['dharma_navigation'].arguments['docking'] == 'false'
    assert '/docking_node' in stack.node_names(on)
    assert '/docking_node' not in stack.node_names(off)
    assert 'docking_node' in stack.known_sections()


def test_docking_is_off_by_default():
    """A product turns docking on (config/bringup.yaml); without it navigation gets false."""
    assert stack.Options.docking is False
    o = options()
    assert by_package(stack.compose(o))['dharma_navigation'].arguments['docking'] == 'false'
    assert '/docking_node' not in stack.node_names(o)


def test_node_names_under_the_stack_namespace():
    names = stack.node_names(options(stack_ns='fleet/r1'), sim=True)
    assert '/fleet/r1/health_monitor_node' in names
    assert '/fleet/r1/sim_robot_node' in names  # the simulated robot runs with the stack
    assert all(n.startswith('/fleet/r1/') for n in names), names


def test_the_bridge_section_is_known_but_not_started():
    """bridge_node is launched on its own with stack.yaml: its section is no typo."""
    assert 'bridge_node' in stack.known_sections()
    assert '/bridge_node' not in stack.node_names(options())
