# dharma_navigation docs

- `dharma_navigation`: planner, route loader, path follower, obstacle avoidance. Nodes, topics,
  services, parameters and the follower's states: [package README](../dharma_navigation/README.md).
- `dharma_control`: the control mux, the only node that drives `cmd_vel`, with the speed
  envelope, protective field and e-stop: [package README](../dharma_control/README.md).
- Robot geometry, limits and frames come from the product's robot params file (`robot.*`);
  package defaults live in each package's `config/`.
- Runs on ROS 2 Foxy, Humble and Jazzy (CI builds and tests all three). Versions follow SemVer.
