# dharma_mapping docs

`grid_mapper_node` builds the occupancy grid of a site from the LiDAR; `site_manager_node` keeps one directory per place (map, fiducials, routes) and switches them at runtime; `route_recorder_node` teaches routes into the active site.

- Nodes, topics, services and the mapping rules: [README](../README.md).
- Defaults live in `config/`. Products choose `sites_dir` (shared with localization) and pass the robot profile.
- Runs on ROS 2 Foxy, Humble and Jazzy (CI builds and tests all three).
- Versions follow SemVer; products carry a release in `src/dharma`
  (`scripts/update_stack.sh <tag>`).

Future work: a pose graph over scan matches (loop closure) instead of integrating at the TF pose.
