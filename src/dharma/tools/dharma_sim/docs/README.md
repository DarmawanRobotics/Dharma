# dharma_sim docs

`sim_robot_node` (kinematic quadruped, ray-cast LiDAR, drift-free odometry), demo worlds and routes, and `site_fixture` that draws a site from a world.

- Nodes, topics, services and parameters: [README](../README.md).
- Defaults live in `config/`. Products start it next to their bringup with `odometry:=external` and keep their end-to-end tests.
- Runs on ROS 2 Humble and Jazzy (CI builds and tests both).
- Versions follow SemVer; products pin a release tag in their `.repos` file.

Longer guides (architecture, tuning, troubleshooting) will be added here.
