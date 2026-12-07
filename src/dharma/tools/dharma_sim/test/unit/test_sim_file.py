"""config/sim.yaml names the simulated sensor and estimator: the one place for those names."""

from __future__ import annotations

from config_files import sim_params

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
