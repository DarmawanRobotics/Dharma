# dharma_odometry docs

Starts the LiDAR-inertial odometry (`external` by default, for a simulator or another estimator;
FAST-LIO2 or Leg-KILO on request), holds its start until the IMU is still and level, and monitors
the odometry of `odom_topic` (`odometry/status`, `odometry/restarted`). The defaults name no sensor
and no estimator: the robot file and the estimator preset (`config/presets/`) set the topics.

- Nodes, topics, parameters and the monitor's checks: [README](../README.md).
- Defaults live in `config/`. Products pass their tuned files: `params_file`, `robot_params`,
  `site_config`, `fast_lio_params_file`, `leg_kilo_config_file`.
- Code: `dharma_odometry/core/` is pure Python (stillness, restart detection, speed residual,
  monitor), the nodes are thin `DharmaNode` wrappers.
- Runs on ROS 2 Foxy, Humble and Jazzy (CI builds and tests all three).
- Versions follow SemVer; products pin a release tag in their `.repos` file.
