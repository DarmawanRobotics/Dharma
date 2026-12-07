"""The simulator's estimator outputs: the robot file's robot.odometry, else dharma_sim's own."""

from __future__ import annotations

from pathlib import Path

from stub_product import PRODUCT_ROOT

from dharma_bringup import launch as product_launch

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


def test_without_robot_odometry_the_outputs_are_the_simulators_own(tmp_path, monkeypatch):
    # The bringup names no estimator output: dharma_sim decides what it publishes.
    from dharma_sim.core import interfaces

    monkeypatch.setattr(interfaces, 'LIO_ODOMETRY_TOPIC', 'sim/odom')
    monkeypatch.setattr(interfaces, 'LIO_CLOUD_TOPIC', 'sim/cloud')
    robot = tmp_path / 'robot.yaml'
    robot.write_text(SIMULATED_ROBOT)
    assert product_launch.sim_outputs(str(robot))[:2] == ('sim/odom', 'sim/cloud')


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
