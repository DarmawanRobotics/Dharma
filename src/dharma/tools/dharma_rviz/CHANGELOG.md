# Changelog

All notable changes to dharma_rviz. Format: [Keep a Changelog](https://keepachangelog.com), versions
follow [SemVer](https://semver.org).

## [Unreleased]

## [0.4.0] - 2026-12-08

### Changed

- Tuning: one combo box per implementation selector of the node, `controller` and
  `avoidance_mode` on path_follower_node, `policy` on obstacle_avoidance_node. Each shows the
  section of its selected implementation; the others' sections appear with "Show all groups". An
  empty selector (the node picks the implementation from `robot.kinematics`) hides none of its
  sections, as the panel cannot tell which one runs. Before, only the first selector found had a
  combo box, and an empty `controller` hid every controller section.
- A choice written `""` in a parameter description, `("" | a | b)`, is the empty string, so the
  default of `controller` and `avoidance_mode` can be selected again.

## [0.3.0] - 2026-12-07

### Added

- Foxy support next to Humble and Jazzy: rclcpp differences in `compat.hpp`
  (`ParametersClient::describe`, `sendRequest` with a cancel function); CI matrix with Foxy.
- Safety panel: the mode shows `ControlStatus.docking_source` in AUTO while docking drives
  (`AUTO (docking: docking)`), so the operator sees that the docking node and not navigation
  moves the robot.

### Changed

- Tidy-up: one-line doc comments on the panels (the details are in this README).
- Panel tests: services that answer late or never run on a node the test spins itself (Foxy has
  no deferred service responses); the fixture no longer needs `SetUpTestSuite` (gtest 1.8).

### Removed

- Status: the diagnostics line no longer appends the values of the keys `control_mode` and
  `function_mode`; no Dharma package publishes them (a vendor driver's leftover in a
  robot-agnostic panel). The line shows the status message only.

### Fixed

- Layout: every topic of `rviz/robot.rviz` is relative (`map`, `planner/costmap`,
  `navigation/path`, the markers, `initialpose`, `goal_pose`, ...), like the panels' names. In the
  root namespace nothing changes; under a namespace RViz now shows that namespace's map and
  paths, the 2D Pose Estimate reaches localization and the 2D Goal Pose reaches the Go To box
  (before, the layout stayed on the absolute `/map`, `/initialpose` and `/goal_pose`). The robot
  model display reads `robot_description` instead of the fixed `/robot/robot_description`:
  remap it when the robot publishes its model elsewhere
  (`-r robot_description:=/robot/robot_description`).
- Mission: the Go To box refuses a 2D Goal Pose in any frame other than the planner's map frame
  (the `planner/status` header frame, `map` until the first status; empty counts as the map
  frame, a leading `/` is ignored) instead of sending its x, y and yaw to `planner/go_to`, which
  reads them as map coordinates; with a fixed frame of `odom` the robot drove to the wrong place
  without a warning.
- Mission: a grey banner says when `control/status` has not arrived yet or is older than 3 s
  (the e-stop state is unknown); before, the panel looked clear and kept the last e-stop banner
  with no stale hint, unlike the Safety panel.
- Mission: the goal topic is relative (`goal_pose`, was `/goal_pose`), like every other panel
  topic, so a remap or a namespace now reaches it.
- Tuning: Save YAML keys the file by the full node name (`/robot/planner_node:`, was
  `planner_node:`); rcl reads a bare key as a root-namespace node, so a saved file did not match
  the node when the stack runs under a namespace.
- Tuning: the node list is filled from the running graph instead of a hard-coded list of
  root-namespace names (`/planner_node`, ...), which failed with "not running" under the bringup
  namespace and duplicated node names owned by other packages.
- Tuning: switching the implementation (`controller` / `policy`) rebuilds the form and drops
  edits still waiting for Apply; the status line now says `N pending change(s) discarded`
  instead of losing them silently.
- Tuning on Foxy: Load waits until the separate `describe_parameters` client also sees the node
  (`compat::ParametersClient::ready`); a request sent before it matched could be lost and Load
  failed with "did not answer" after 5 s.
- Build with GCC 15 (no `-include cstdint` needed): `<cstdint>` included where fixed-width
  integers are used and before the ROS headers in `tuning/param_yaml.hpp` (Humble's generated
  messages rely on it); the vendored gtest targets get it as a precompiled header.

## [0.2.0] - 2026-10-23

### Added

- Safety panel: E-STOP (always enabled, service and `control/estop_request`), release,
  AUTO / REMOTE mode, ControlStatus with e-stop reasons, armed, field state, clearance and
  speed scale.
- Mission: Go To (`planner/go_to`, `planner/cancel`, PlannerStatus; 2D Goal Pose fills the pose),
  Resume, pause reasons and progress, LocalizationStatus state, source and sigma.
- Status: HealthStatus (level, issues, speed limit), OdometryStatus; stale values greyed out
  with their age.
- `RosPanel` base with its own executor and a `ServiceCaller` with timeouts; pure helpers in
  `src/common` (status names, colours, staleness, formatting, YAML).
- gtests: helpers, panels in-process (offscreen Qt), pluginlib loading; shared tooling and CI.

### Changed

- dharma_interfaces 0.2.0: typed NavigationStatus, LocalizationStatus, ControlStatus,
  HealthStatus; `navigation/start|stop|pause|resume` and `route/start|stop` are Trigger
  services; `navigation/load_path` takes `path`.
- Mission split into route, navigation and go-to sections; Start and Go are disabled during an
  e-stop.
- Tuning: apply on change is off by default; ranges, read-only and choices from the node's
  descriptors; arrays edited one item per line; selectors `controller` and `policy`; node list
  refreshed from the graph.
- `rviz/robot.rviz`: one panel of each kind, map, planner path, costmap, route and avoidance
  markers.

### Fixed

- Duplicate panels in `robot.rviz`; every panel instance now has a unique node name.
- Tuning: the wheel edited gains while scrolling; values clipped to ±1e6 and 4 decimals;
  `wait_for_service` blocked RViz; a second Load could mix two nodes' parameters; string arrays
  split on commas; YAML export lost precision (now shortest round-trip, written atomically).
- Tag panel buttons stuck disabled when a call never returned (timeout).
- Diagnostics showed only the first status of a message (now the worst of all publishers).
- Values never went stale.

### Removed

- MissionStatus display and the SetBool services (`route/record`, `navigation/start_nav`).

## [0.1.0] - 2026-10-18

### Added

- Split out of Molly (with the Pashupati history it grew from) as part of the Dharma stack.

### Changed

- Packages renamed `molly_*` → `dharma_*`; default paths under `~/dharma` and `~/.dharma`.
