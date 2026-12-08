"""The simulator's estimator outputs: the robot file's robot.odometry, else dharma_sim's own."""

from __future__ import annotations

from fnmatch import fnmatchcase
from pathlib import Path

from stub_product import PRODUCT_ROOT
import yaml

from dharma_bringup import launch as product_launch
from dharma_bringup import stack

SIMULATED_ROBOT = """/**:
  ros__parameters:
    robot:
      name: bare
      kinematics: omni
      base_height: 0.35
      footprint: {front: 0.4, rear: 0.4, half_width: 0.28}
      limits:
        max_vx: 0.8
        max_vy: 0.4
        max_wz: 1.0
        max_accel: 0.5
        max_decel: 0.6
        max_yaw_accel: 1.5
        reaction_time: 0.25
"""


def simulators_own(robot: str, *files: str) -> tuple[str, str, str]:
    """Return the topics dharma_sim resolves from its config/sim.yaml, the robot file and files."""
    # what sim_robot_node is given: its shipped file, then robot_params, then params_file
    from ament_index_python.packages import get_package_share_directory

    from dharma_bringup import bringup, params
    from dharma_sim.core.config import SimConfig
    from dharma_sim.core.interfaces import interfaces
    from dharma_utils.config import build, entries

    shipped = Path(get_package_share_directory('dharma_sim')) / 'config' / 'sim.yaml'
    data = bringup.merge_files([str(shipped), robot, *files])
    names = {entry.name for entry in entries(SimConfig)}
    values = {}
    for section in (s for s in data if s in ('/**', 'sim_robot_node')):
        values.update(params.flatten(data[section]['ros__parameters']))
    cfg = build(SimConfig, {n: v for n, v in values.items() if n in names})
    found = interfaces(cfg, *bringup.robot_description(robot), driver_given=False)
    return found.lio_topic, found.cloud_topic, found.imu_topic


def test_without_robot_odometry_the_outputs_are_the_simulators_own(tmp_path):
    # The bringup names no estimator output: dharma_sim decides what it publishes.
    robot = tmp_path / 'robot.yaml'
    robot.write_text(SIMULATED_ROBOT)
    assert product_launch.sim_outputs(str(robot)) == simulators_own(str(robot))


def test_a_parameter_file_that_renames_the_simulators_outputs_names_them(tmp_path):
    # A product sim.yaml renames what the simulator publishes; the bringup follows it.
    robot = tmp_path / 'robot.yaml'
    robot.write_text(SIMULATED_ROBOT)
    outputs = ('lio_topic', 'lio_cloud_topic', 'imu_topic')
    renamed = {n: f'renamed/{n}' for n in outputs}
    sim = {'sim_robot_node': {'ros__parameters': renamed}}
    own = simulators_own(str(robot), _written(tmp_path, sim))
    assert own == tuple(renamed[n] for n in outputs)
    assert product_launch.sim_outputs(str(robot), sim) == own


def _written(tmp_path, data: dict) -> str:
    path = tmp_path / 'params.yaml'
    path.write_text(yaml.safe_dump(data))
    return str(path)


def test_the_robot_files_odometry_names_the_outputs():
    robot = str(PRODUCT_ROOT / 'config' / 'robot.yaml')
    assert product_launch.sim_outputs(robot) == (
        '/Odometry',
        '/cloud_registered_body',
        '/livox/imu',
    )


def test_the_bringup_sources_name_no_estimator_output():
    sources = Path(product_launch.__file__).parent.glob('*.py')
    named = [
        f'{source.name}: {word}'
        for source in sources
        for word in ('Odometry', 'cloud_registered', 'camera_init')
        if word in source.read_text()
    ]
    assert named == []


def _renamed_robot(tmp_path) -> str:
    """Return a robot file whose estimator and IMU have other names than dharma_sim's."""
    data = yaml.safe_load(SIMULATED_ROBOT)
    data['/**']['ros__parameters']['robot'].update(
        {
            'sensors': {
                'imus': ['main'],
                'imu': {'main': {'topic': 'imu/data', 'frame': 'imu_link', 'rate_hz': 0.0}},
            },
            'odometry': {
                'imu': 'main',
                'topic': '/lio/odom',
                'cloud_topic': 'lio/cloud',
                'world_frame': 'lio_world',
                'body_frame': 'lio_body',
            },
        }
    )
    return _written(tmp_path, data)


def test_the_stack_reads_the_estimator_names_the_simulator_publishes(tmp_path):
    # A product robot file with other names needs no restating in its sim.yaml.
    robot = _renamed_robot(tmp_path)
    assert product_launch.sim_outputs(robot) == ('/lio/odom', 'lio/cloud', 'imu/data')
    names = {k: v['ros__parameters'] for k, v in product_launch.sim_estimator(robot).items()}
    assert names == {
        'lidar_sector_node': {'input': {'pointcloud_topic': '/lio/cloud'}},
        'odometry_monitor_node': {'odom_topic': '/lio/odom', 'imu_topic': '/imu/data'},
        'localization_node': {
            'lio_odom_frame': 'lio_world',
            'lio_body_frame': 'lio_body',
            'imu_frame': 'imu_link',
            'leveling': {'imu_topic': '/imu/data'},
            'scan_match': {'cloud_topic': '/lio/cloud'},
        },
        'grid_mapper_node': {'cloud_topic': '/lio/cloud'},
        stack.HEALTH_NODE: {
            'sensors': {'topics': ['lio/cloud:5.0', '/lio/odom:8.0']},
            'degradation': {
                'rules': ['sensor:*/lio/cloud=0.5', 'sensor:*/lio/odom=0.5', 'tf:*=0.5']
            },
        },
    }


def test_the_estimator_names_follow_the_simulators_own_without_robot_odometry(tmp_path):
    robot = tmp_path / 'robot.yaml'
    robot.write_text(SIMULATED_ROBOT)
    lio, cloud, imu = (f'/{t.lstrip("/")}' for t in simulators_own(str(robot)))
    names = product_launch.sim_estimator(str(robot))
    assert names['odometry_monitor_node']['ros__parameters'] == {
        'odom_topic': lio,
        'imu_topic': imu,
    }
    assert names['grid_mapper_node']['ros__parameters'] == {'cloud_topic': cloud}


def test_health_watches_the_simulators_outputs_and_slows_down_in_any_namespace(tmp_path):
    # Health's topics stay as the simulator names them; a rule matches the resolved name.
    robot = tmp_path / 'robot.yaml'
    robot.write_text(SIMULATED_ROBOT)
    lio, cloud, _ = simulators_own(str(robot))
    health = product_launch.sim_estimator(str(robot))[stack.HEALTH_NODE]['ros__parameters']
    assert [entry.split(':')[0] for entry in health['sensors']['topics']] == [cloud, lio]
    rules = [r.rpartition('=') for r in health['degradation']['rules']]
    for topic in (cloud, lio):
        for name in (f'/{topic}', f'/r1/{topic}', f'/fleet/r1/{topic}'):
            scales = [float(s) for p, _, s in rules if fnmatchcase(f'sensor:{name}', p)]
            assert scales and min(scales) == 0.5, name
    assert ('tf:*', '=', '0.5') in rules
