# dharma_bridge docs

`dharma_bridge` is the robot side of the handheld teleop protocol v2: sealed UDP sessions with
the DharmaController app, one remote source of the control mux.

- Nodes, topics and parameters: [README](../README.md).
- Code: `dharma_bridge/core/` is pure Python (the protocol codec, the session and the policies),
  the node is a thin `DharmaNode` wrapper.
- Runs on ROS 2 Foxy, Humble and Jazzy (CI builds and tests all three).
- Versions follow SemVer; products carry a release in `src/dharma`
  (`scripts/update_stack.sh <tag>`).
