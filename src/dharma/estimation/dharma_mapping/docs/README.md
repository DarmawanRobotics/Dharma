# dharma_mapping docs

`grid_mapper_node` builds an occupancy grid from the LiDAR; `site_manager_node` keeps one directory per place (map, tags, POIs, tours, routes) and switches them at runtime.

- Nodes, topics, services and parameters: [README](../README.md).
- Defaults live in `config/`. Products choose `sites_dir`.
- Runs on ROS 2 Humble and Jazzy (CI builds and tests both).
- Versions follow SemVer; products pin a release tag in their `.repos` file.

Longer guides (architecture, tuning, troubleshooting) will be added here.
