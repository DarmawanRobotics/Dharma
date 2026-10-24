# dharma_rviz docs

RViz panels: Mission, Safety, Status, Tuning and Tags, and `rviz/robot.rviz` with the map, planner
path and costmap and the markers of navigation, routes, avoidance, perception and tags.

- Panels, topics and services: [README](../README.md).
- Robot topics are relative: remap `battery`, `motor_temperature` and `cmd_vel` to the driver
  namespace.
- Layout: `src/common` pure helpers (gtested without Qt), `src/ros_panel.cpp` the base panel,
  `src/mission` the Mission sections, `src/tuning` the editors, loader and YAML export.
- Runs on ROS 2 Humble and Jazzy (CI builds and tests both).
- Versions follow SemVer; products pin a release tag in their `.repos` file.
