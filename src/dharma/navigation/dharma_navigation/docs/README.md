# dharma_navigation docs

`dharma_navigation`: route loader, holonomic path follower with path shift, obstacle avoidance and the A* path finder. `dharma_control`: the control mux, the only node that drives `cmd_vel`, with the speed envelope, protective field and e-stop.

- Nodes, topics, services and parameters: [README](../README.md).
- Defaults live in `dharma_control/config/`, `dharma_navigation/config/`. Speeds, footprint and timeouts are product values: pass a params file.
- Runs on ROS 2 Humble and Jazzy (CI builds and tests both).
- Versions follow SemVer; products pin a release tag in their `.repos` file.

Longer guides (architecture, tuning, troubleshooting) will be added here.
