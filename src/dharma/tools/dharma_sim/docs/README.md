# dharma_sim docs

`sim_robot_node` (kinematic body, ray-cast Mid-360, drifting LiDAR-inertial odometry, latency
and dropouts from seeded scenarios), worlds, scenarios and routes, and the site fixture that
draws a site from a world.

- Node, models, scenarios, parameters and launch: [README](../README.md).
- Defaults live in `config/`. Products start it next to their bringup (odometry external) and
  keep their end-to-end tests.
- Runs on ROS 2 Foxy, Humble and Jazzy (CI builds and tests all three).
- Versions follow SemVer; products pin a release tag in their `.repos` file.

Longer guides (architecture, tuning, troubleshooting) will be added here.
