# dharma_health docs

`health_monitor_node` checks topic rates, expected nodes, odometry and localization, the protective field, the e-stop and the computer, and publishes `health/status` (JSON) and diagnostics.

- Nodes, topics, services and parameters: [README](../README.md).
- Defaults live in `config/`. Products set `expected_nodes`, `topics`, `diagnostics_topic` and `status_prefix`.
- Runs on ROS 2 Humble and Jazzy (CI builds and tests both).
- Versions follow SemVer; products pin a release tag in their `.repos` file.

Longer guides (architecture, tuning, troubleshooting) will be added here.
