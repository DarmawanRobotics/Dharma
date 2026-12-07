# dharma_perception docs

`lidar_sector_node` (front sector scan and fail-safe 360-degree safety scan) and
`image_throttle_node` (the camera for the fiducial detector).

- Nodes, topics, parameters, pipeline and known limits (near-field blind zone, negative
  obstacles, motion distortion): [README](../README.md).
- Defaults live in `config/`; the robot profile comes from the product.
- Runs on ROS 2 Foxy, Humble and Jazzy (CI builds and tests all three).
- Versions follow SemVer; products carry a release in `src/dharma`
  (`scripts/update_stack.sh <tag>`).
