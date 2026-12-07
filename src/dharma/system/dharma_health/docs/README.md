# dharma_health docs

`health_monitor_node` checks sensor rates and stamp ages, TF edge ages, the odometry,
localization, control and safety-scan states, expected nodes and the computer, and publishes
`health/status` (`HealthStatus` with a speed scale) and `diagnostics`.

- Nodes, topics, checks and parameters: [README](../README.md).
- Defaults live in `config/`. Products set `sensors.topics`, `nodes.expected` and
  `degradation.rules` for their robot, and pass `robot_params`.
- Code: `dharma_health/core/` is pure Python (one `Check` per family in `core/checks/`, the
  report in `core/report.py`), the node is a thin `DharmaNode` wrapper.
- Runs on ROS 2 Foxy, Humble and Jazzy (CI builds and tests all three).
- Versions follow SemVer; products carry a release in `src/dharma`
  (`scripts/update_stack.sh <tag>`).
