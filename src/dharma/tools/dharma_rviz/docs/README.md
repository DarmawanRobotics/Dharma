# dharma_rviz docs

RViz panels: Mission, Safety, Status, Tuning and Tags, and `rviz/robot.rviz` with the map, planner
path and costmap and the markers of navigation, routes, avoidance, perception and tags.

- Panels, topics and services: [README](../README.md).
- Robot topics are relative: remap `battery`, `motor_temperature` and `cmd_vel` to the driver
  namespace.
- Layout: `src/common` pure helpers (gtested without Qt), `src/ros_panel.cpp` the base panel,
  `src/mission` the Mission sections, `src/tuning` the editors, loader and YAML export.
- Runs on ROS 2 Foxy, Humble and Jazzy (CI builds and tests all three). rclcpp differences live
  in `include/dharma_rviz/compat.hpp` (one `DHARMA_RVIZ_LEGACY_RCLCPP` switch): on Foxy the
  parameter descriptors come from the node's `describe_parameters` service directly, and a
  timed-out call is ignored when its answer arrives late instead of being dropped from the client.
- Versions follow SemVer; products carry a release in `src/dharma`
  (`scripts/update_stack.sh <tag>`).
