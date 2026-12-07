# dharma_navigation docs

- Nodes, topics, services, parameters and the follower's states: [package README](../README.md).
- The control mux that drives `cmd_vel` (speed envelope, protective field, e-stop) is
  [dharma_control](../../dharma_control/README.md).
- Robot geometry, limits and frames come from the product's robot params file (`robot.*`);
  package defaults live in `config/`.
- Runs on ROS 2 Foxy, Humble and Jazzy (CI builds and tests all three). Versions follow SemVer.
