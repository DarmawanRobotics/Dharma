<div align="center">

# dharma_rviz

**RViz panels to operate and tune a Dharma robot: mission, safety (e-stop and mode), status,
live parameter tuning and fiducial tags.**

[![CI](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![Qt](https://img.shields.io/badge/Qt-5-41CD52?logo=qt&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Panels](#panels) · [Usage](#usage) · [Build](#build)

</div>

---

## Panels

Each one is added from **Panels → Add New Panel**. Every panel instance has its own node
(`dharma_rviz_<panel>_<pid>_<n>`), pumped from the Qt event loop; service calls never block RViz
and fail with a message after a timeout instead of leaving buttons disabled.

| Panel                    | Calls                                                                                                                                                                          | Shows                                                                                                                    |
| ------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------ |
| Mission (`ControlPanel`) | `localization/start`, `route/start`, `route/stop`, `route/mark_stop_point`, `navigation/load_path`, `navigation/start\|stop\|pause\|resume`, `planner/go_to`, `planner/cancel` | `localization/status`, `navigation/status` (state, progress, pause reasons), `planner/status`, `route/saved`, the e-stop |
| Safety (`SafetyPanel`)   | `control/estop/engage` (+ `control/estop_request`), `control/estop/release`, `control/set_mode`                                                                                | `control/status`: mode, remote source, docking source, e-stop reasons, armed, protective field, clearance, speed scale   |
| Status (`StatusPanel`)   | —                                                                                                                                                                              | `battery`, `motor_temperature`, `diagnostics` (worst of all), `health/status`, `odometry/status`, `cmd_vel`              |
| Tuning (`TuningPanel`)   | parameter services of any node                                                                                                                                                 | its parameters, ranges and read-only flags from the node's descriptors                                                   |
| Tags (`TagPanel`)        | `localization/record_tags`, `localization/start`                                                                                                                               | `localization/status`                                                                                                    |

- **Mission**: Start, Resume and Go are disabled while `control/status` reports the e-stop
  (navigation refuses them anyway); Stop is always available. Until `control/status` arrives,
  and once it is older than 3 s, a grey banner says the e-stop state is unknown or stale. RViz's _2D Goal Pose_ tool
  (`goal_pose`) only fills in the Go To pose, Go sends it. `planner/go_to` takes poses in the
  planner's map frame (the robot profile's `frames.map`, read from the `planner/status` header;
  `map` until the first status). A goal in any other frame (an RViz fixed frame of `odom`, for
  example) is refused with a message naming both frames and the pose stays as it was; an empty
  frame counts as the map frame, and a leading `/` is ignored.
- **Safety**: the E-STOP button is never disabled and sends both the Trigger service and the
  `control/estop_request` topic on every press. The mode names who drives: the remote source in
  REMOTE (`REMOTE (joy)`), the docking source in AUTO while docking drives
  (`AUTO (docking: docking)`).
- **Status**: values that stop arriving for 3 s are greyed out with their age.
- **Tuning**: edits wait for **Apply** (_Apply on change_ is off by default); spin boxes take the
  mouse wheel only once focused; ranges come from `describe_parameters` and read-only
  parameters are disabled; choices listed in a description (`(a | b)`) become a combo box;
  arrays are edited one item per line; `controller` / `policy` select which implementation
  section is shown (switching it is sent at once and rebuilds the form; edits still waiting for
  Apply are dropped and the status line says how many). The node list comes from the running graph (↻ lists it again), so it holds
  the nodes under their real namespace. **Save YAML** writes every shown value at full precision,
  keyed by the full node name (`/robot/planner_node:`), so the file matches that node under its
  namespace.

## Usage

[rviz/robot.rviz](rviz/robot.rviz) loads one of each panel with the map, planner path and costmap,
the navigation, route, avoidance, perception and tag markers. The panels and the layout's
displays and tools (2D Pose Estimate on `initialpose`, 2D Goal Pose on `goal_pose`) use relative
names, so RViz follows the namespace it runs in: `map` is `/map` in the root namespace and
`/r1/map` with `-r __ns:=/r1`. Remap the robot's own topics (driver, robot model) to the robot's
namespace:

```bash
rviz2 -d $(ros2 pkg prefix dharma_rviz)/share/dharma_rviz/rviz/robot.rviz \
  --ros-args -r battery:=/robot/battery -r cmd_vel:=/robot/cmd_vel \
  -r motor_temperature:=/robot/motor_temperature \
  -r robot_description:=/robot/robot_description
```

## Build

Needs [`dharma_interfaces`](../../core/dharma_interfaces), in the same
workspace.

```bash
cd Dharma                          # the hub workspace: the stack is in src/dharma
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to dharma_rviz
colcon test --packages-select dharma_rviz && colcon test-result --verbose
```

Layout: `src/common` pure helpers (gtested without Qt), `src/ros_panel.cpp` the base panel,
`src/mission` the Mission sections, `src/tuning` the editors, loader and YAML export.

The tests are gtests: pure helpers (`src/common`), the panels in-process with an offscreen Qt
and a fake server node, and every panel loaded through pluginlib. The package builds on Foxy,
Humble and Jazzy; the rclcpp differences (Foxy has no `describe_parameters` on the parameter
client and no request ids to drop a timed-out call) are kept in
[`compat.hpp`](include/dharma_rviz/compat.hpp). It also builds with GCC 15 without extra flags:
the sources include `<cstdint>` themselves, and the gtest library ament builds from
`gtest_vendor` (whose sources rely on it implicitly) gets it as a precompiled header.

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one folder per part in the hub:
[utils](../../core/dharma_utils) ·
[interfaces](../../core/dharma_interfaces) ·
[odometry](../../estimation/dharma_odometry) ·
[localization](../../estimation/dharma_localization) ·
[perception](../../perception/dharma_perception) ·
[mapping](../../estimation/dharma_mapping) ·
[navigation](../../navigation/dharma_navigation) ·
[control](../../navigation/dharma_control) ·
[neupan](../../navigation/dharma_neupan) ·
[health](../../system/dharma_health) ·
[console](../../system/dharma_console) ·
[bringup](../../system/dharma_bringup) ·
[bridge](../../system/dharma_bridge) ·
**rviz** ·
[sim](../dharma_sim).

A robot runs a Dharma release (a checkout of a hub tag) with its own config folder
and passes its robot and site values in its own parameter files, on top of the package defaults
in `config/`. Releases follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_rviz is released under the [Apache License 2.0](LICENSE).
