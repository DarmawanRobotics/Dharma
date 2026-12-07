# dharma_localization docs

`map → odom` from an EKF fed by fiducials in the camera (any detector that puts tag frames on
TF), operator pose estimates and optional scan matching; the gravity-aligned bridge of the
LiDAR-inertial odometry.

- Nodes, topics, services, parameters and the estimator: [README](../README.md).
- Defaults live in `config/`; the code (`core/config.py`) documents every parameter.
- Runs on ROS 2 Foxy, Humble and Jazzy (CI builds and tests all three).
- Versions follow SemVer; products carry a release in `src/dharma`
  (`scripts/update_stack.sh <tag>`).
