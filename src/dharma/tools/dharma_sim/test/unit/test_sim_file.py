"""config/sim.yaml names the simulated sensor and estimator: the one place for those names."""

from __future__ import annotations

from config_files import sim_params
import yaml

from dharma_sim.core.config import SimConfig
from dharma_sim.utils.files import sim_config
from dharma_utils.config import build

NAMES = {
    'lio_topic': 'Odometry',
    'lio_cloud_topic': 'cloud_registered_body',
    'lio_odom_frame': 'camera_init',
    'lio_body_frame': 'body',
    'imu_topic': 'livox/imu',
    'lidar.frame': 'livox_frame',
    'lidar.imu_frame': 'livox_imu_frame',
}


def test_the_sim_file_names_the_simulated_sensor():
    """A2: every sensor and estimator name is written in config/sim.yaml, relative."""
    params = sim_params()
    assert {name: params.get(name) for name in NAMES} == NAMES


def test_sim_config_is_the_shipped_file():
    """The bringup reads the simulator's names from its file, not from the code defaults."""
    assert sim_config() == build(SimConfig, sim_params())


def test_sim_config_takes_the_files_the_launch_passes(tmp_path):
    """A product's robot_params and params_file override sim.yaml for the bringup as well."""
    robot = tmp_path / 'robot.yaml'
    robot.write_text(
        yaml.safe_dump({'/**': {'ros__parameters': {'imu_topic': 'imu/data', 'robot': {}}}})
    )
    extra = tmp_path / 'stack.yaml'
    extra.write_text(
        yaml.safe_dump(
            {
                '/**/sim_robot_node': {'ros__parameters': {'lio_topic': 'lio/odom'}},
                '/other/sim_robot_node': {'ros__parameters': {'lio_cloud_topic': 'other'}},
                'map_node': {'ros__parameters': {'lio_cloud_topic': 'other'}},
            }
        )
    )
    got = sim_config((str(robot), '', str(extra)))
    assert (got.imu_topic, got.lio_topic) == ('imu/data', 'lio/odom')
    assert got.lio_cloud_topic == sim_params()['lio_cloud_topic']  # not this node's sections


def test_sim_config_takes_the_node_namespace(tmp_path):
    """A section under the node's full name applies only in that namespace."""
    extra = tmp_path / 'sim.yaml'
    extra.write_text(
        yaml.safe_dump({'robot1': {'sim_robot_node': {'ros__parameters': {'lio_topic': 'a'}}}})
    )
    assert sim_config([str(extra)], '/robot1').lio_topic == 'a'
    assert sim_config([str(extra)]).lio_topic == sim_params()['lio_topic']
