# dharma_perception docs

`lidar_sector_node` (sector and 360-degree safety scan), `image_throttle_node` (the camera for the tag detector) and `visitor_tracker_node` (people around the robot from the LiDAR).

- Nodes, topics, services and parameters: [README](../README.md).
- Defaults live in `config/`. Camera person detection is not here: products bring their own.
- Runs on ROS 2 Humble and Jazzy (CI builds and tests both).
- Versions follow SemVer; products pin a release tag in their `.repos` file.

Longer guides (architecture, tuning, troubleshooting) will be added here.
