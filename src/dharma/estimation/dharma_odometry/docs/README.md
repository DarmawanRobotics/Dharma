# dharma_odometry docs

Starts the odometry (FAST-LIO2 by default, Leg-KILO optional, or `external` for the simulator), holds the start until the IMU is still, watches `/Odometry` and records taught routes.

- Nodes, topics, services and parameters: [README](../README.md).
- Defaults live in `config/`. Products pass their tuned files: `params_file`, `fast_lio_params_file`, `leg_kilo_config_file`.
- Runs on ROS 2 Humble and Jazzy (CI builds and tests both).
- Versions follow SemVer; products pin a release tag in their `.repos` file.

Longer guides (architecture, tuning, troubleshooting) will be added here.
