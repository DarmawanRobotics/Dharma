# Changelog

All notable changes to dharma_bringup. Format: [Keep a Changelog](https://keepachangelog.com),
versions follow [SemVer](https://semver.org).

## [Unreleased]

### Added

- `check.margin_problems` checks control_mux_node's static sizes too while
  `field.static_enabled` is on: `field.static_lateral_margin` against the side band and
  `field.static_margin` against the band ahead, as `lateral_margin` and `margin` (a negative one
  is the moving size, checked already). A static wall the field lets closer than the band is
  filtered out as the robot itself.
- `check.margin_problems` checks the lanes beside the body against lidar_sector_node's
  `filter.self_margin_side` when it is set (not negative), else `filter.self_margin`: a wide
  band ahead for a LiDAR guard no longer forces wide lanes.
- `pairing.visibility_problems(files)`, run by `check_folder` on the robot folder's
  `stack.yaml`: lidar_sector_node `visibility.enabled` needs `known_free.enabled` on
  control_mux_node and path_follower_node (the grid replaces the near-field memory, only the
  known-free rule keeps the robot out of unseen space), and the rule without visibility stays
  inactive: either mismatch is a problem.

- The robot's tuning file `~/.dharma/tuning.yaml` (`DHARMA_TUNING_FILE`): read by `robot` after the
  folder's `stack.yaml`, before `params_file`; every value announced at start, a broken file
  skipped with a warning. dharma_bridge's `field_size` writes it.
- `check.margin_problems(files)`, run by `check_folder` (and so `scripts/check_robot.py`) on the
  robot folder's `stack.yaml`: the swept lanes (control_mux_node `field.lateral_margin`,
  path_follower_node `safety.lateral_margin`) must reach 0.01 m beyond lidar_sector_node
  `filter.self_margin`, or a wall closer than that ahead is not seen in the lane (in a sim of a
  narrow-aisle profile the field let the robot on toward it), and `path_shift.clearance` must
  not be below `safety.lateral_margin`. The package defaults and every robot folder in
  dharma_robots pass.
- `stack.SEPARATE` names `bridge_node` (dharma_bridge), which is started on its own with the robot
  folder's `stack.yaml` as `params_file`: a `bridge_node` section there (its
  `commands.robot_commands`) is no longer reported as a typo by the launch and `check_robot.py`.

### Changed

- Health reads the LiDAR on dharma_perception's `perception/cloud_preview` instead of the LiDAR
  topic: the launch derives health `sensors.relays` `"<lidar topic>=perception/cloud_preview"`
  (`wiring.LIDAR_RELAY`), united with the folder's `sensors.relays` by watched topic (the
  folder's entry wins). The issue names stay `sensor:<lidar topic>` and health no longer takes
  the whole cloud. `"<lidar topic>=<lidar topic>"` in the folder's `stack.yaml` keeps the old
  subscription. Needs dharma_health with `sensors.relays` and dharma_perception with the preview.
  `sim` is unchanged.

### Fixed

- odometry_monitor_node gets the driver's odom when `robot.odometry.topic` is empty, as health and
  localization already did. Without it the monitor reported "odometry lost", health made that an
  error with speed scale 0, and no command moved the robot (S10 Pro).
- `test_sim_bringup.py::test_no_node_exited` waits, spinning its probe up to the module's
  `STARTUP_SEC`, until every node the launch started is in the graph, and names the ones still
  missing: it looked at the graph once and failed on a busy CI runner with
  `started, not in the graph: ['/docking_node']` when that node registered late.
  `test_every_node_of_the_stack_runs` names the missing nodes too.
- `test_sim_bringup.py::test_health_reports_no_error` waits, spinning its probe up to the module's
  `STARTUP_SEC`, for a health status received from then on that is not `ERROR`, and names the
  issues of the last one: it looked at the next status once and failed with
  `health ERROR: ['protective field: no fresh safety scan']` when perception came up last on a busy
  computer, before its first safety scans reached the mux and health. A start-up `ERROR` that
  clears passes; one that stays fails; a status from before the wait does not count.
  `Stack.wait_health` does the waiting, with tests on a scripted probe.

## [0.4.0] - 2026-12-08

### Added

- **BREAKING** The robot config folder (CLEANUP T1): `launch/robot.launch.py` and
  `launch/sim.launch.py` of this package take `config:=<folder>` (default: the variable
  `DHARMA_ROBOT_CONFIG`), a folder with `robot.yaml`, `bringup.yaml`, `stack.yaml`, `sim.yaml`
  and `sites/` (all but `robot.yaml` optional; `sim` runs without a folder). `sites/` is the
  default `sites_dir` of `robot` when the folder has one. `robot(config='', **defaults)` and
  `sim(config='', **defaults)` take the folder as the default of `config:=`;
  `launch_utils.resolve()` and `merged_files()` take the folder instead of a package. The folder's
  `bringup.yaml` is read when the launch runs (before: when the description was built), so
  `--show-args` shows the defaults of `Options`; the precedence is unchanged. New module
  `folder.py` (`config_folder`, `config_file`, `config_sites`, `robot_file`, which replaces
  `launch_utils.default_robot_params`).
- `check.py`: `check_folder(path, strict=False)` returns the problems of a robot config folder
  against the built stack (the robot file as the launch reads it, `bringup.yaml`, node sections
  that name no node, overrides that restate a package default, retired tag and docking
  parameters, docking on the simulator without a charging confirmation); `pending(path)` lists
  the fields still to be measured or named, which `strict=True` counts as problems.
- The tests of the former template package `robot_bringup` run here against the hub's
  `robots/example` (`test_example_folder.py`, `test_example_vendor.py`, `test_sim_bringup.py`),
  with every guard they had; `test_config_folder.py` covers `config:=`.

### Migration

- A product made from the former template keeps working: `robot('my_robot_bringup')` still reads
  that package's share `config/` (a built package of a name without `/`, unless a folder of
  that name has `robot.yaml`). To move,
  copy its `config/*.yaml` into a folder and run
  `ros2 launch dharma_bringup robot.launch.py config:=<folder>`.

### Changed

- README: the Dharma section lists every part of the stack, as the other packages' READMEs do.
- `sim()` derives the stack's estimator names from the simulator's outputs (`sim_outputs`, the
  robot file's `robot.odometry.*` and IMU, else dharma_sim's `config/sim.yaml`) instead of taking
  them fixed from dharma_sim's `config/stack.yaml`: `odometry_monitor_node` `odom_topic` and
  `imu_topic`, `localization_node` `lio_odom_frame`, `lio_body_frame`, `imu_frame`,
  `leveling.imu_topic` and `scan_match.cloud_topic`, `grid_mapper_node` `cloud_topic` and
  `lidar_sector_node` `input.pointcloud_topic`, the topics at the root. They are laid over
  dharma_sim's `config/stack.yaml` and under the product's `sim.yaml` and `params_file`, which
  still win. Why: a product robot file with other names had to restate them in its `sim.yaml`.
  New: `launch.sim_interfaces`, `launch.sim_estimator`, `stack.sim_estimator_params` and the
  `estimator=` argument of `launch_utils.resolve`.
- `sim()` derives the health monitor's `sensors.topics` and `degradation.rules` for the
  simulator's cloud and odometry the same way (`stack.sim_health`; rates 5 and 8 Hz, scale 0.5,
  plus `tf:*`): before, dharma_sim's `config/stack.yaml` named `cloud_registered_body` and
  `Odometry`, so health watched the wrong topics for a product with other estimator names.

- **BREAKING** `robot()` stops with a `BringupError` naming the fields while a method without a
  preset (`external` included) leaves no odometry topic (`robot.odometry.topic` empty and no driver
  `odom_topic`, its fallback), `rate_hz` at 0 or, for `mode: bridge`, `world_frame` or `body_frame`
  empty: health would have no odometry rate or staleness rule and localization no estimator frames.
  Before, `external` only logged a warning and an estimator without a preset was not checked for
  `rate_hz`. `robot.odometry.watch: false` runs anyway with a `WARNING robot.odometry.watch is
false` note naming the empty fields (and that health reports `odometry:unwatched` when no topic
  or rate is left). `sim()` is unchanged. `launch_utils.no_preset` is replaced by
  `wiring.check_watched` and `wiring.unwatched_odometry`; `launch_utils.wire` returns the notes as
  a fifth value. Needs dharma_utils with `robot.odometry.watch`.

- The odometry methods are dharma_odometry's method registry (`dharma_odometry.methods`) instead
  of a fixed list: `odometry:=` and `robot.odometry.method` accept any registered method, and an
  unknown one fails with the registered names. The preset comes from the method's descriptor
  (`fast_lio`: the same `config/presets/fast_lio.yaml`); a method without a preset puts its
  descriptor's `publishes` under the robot file (the robot file wins). The health monitor's
  expected nodes and the known parameter file sections take the estimator node from the
  descriptor. `bringup.ODOMETRY_METHODS` and `stack.ESTIMATOR_NODES` are replaced by
  `bringup.odometry_methods()` and `stack.estimator_nodes()`; `launch_utils.PRESETS` is gone.
  `fast_lio`, `external` and the defaults behave as before. Needs dharma_odometry with
  `dharma_odometry.methods`.

- **BREAKING:** `fiducials` defaults to `false` (was `true`): the stack starts no camera throttle
  and no tag detector, and health no longer expects them, unless the product turns them on
  (CLEANUP A3). Migration: a product that reads tags adds `fiducials: true` to its
  `config/bringup.yaml` (or passes `fiducials:=true`, or `robot(..., fiducials=True)`). `sim`
  keeps `false` unless the `sim:` block sets it.
- `sim()` asks dharma_sim which odometry, cloud and IMU topics the simulator publishes:
  `launch.sim_outputs(robot_params, stack_params)` builds the simulator's configuration from the
  files its node gets (dharma_sim's `config/sim.yaml`, the robot file, the merged stack file) and
  calls `dharma_sim.core.interfaces.interfaces()`. The robot file's `robot.odometry` still wins;
  a product `sim.yaml` that renames a simulator output is now followed by the remaps and health.
  The bringup no longer names an estimator output itself (CLEANUP A2).

### Removed

- `stack.LIO_OUTPUTS` (the FAST-LIO names `Odometry` and `cloud_registered_body`), and with it the
  default `outputs` of `stack.sim_remaps()` (now empty) and `stack.sim_sensor_topics()` (now
  required). Pass the topics `launch.sim_outputs()` returns.

### Fixed

- The stub product of the tests (`test/product/config/stack.yaml`, `sim.yaml`) keys its node
  sections `/**/<node>`, as a product should, instead of bare node names.

## [0.3.0] - 2026-12-07

### Added

- The package: an empty ament_python package with the shared tooling of the stack.
- The composition of the stack, moved from the Dharma template's `robot_bringup`: `stack.py`,
  `bringup.py` and `launch_utils.py` with their tests. `dharma_bringup.launch.robot(package)` and
  `sim(package)` replace the template's two launch files; the product's `config/robot.yaml`,
  `stack.yaml` and `sim.yaml` are read from the share of the named package instead of a fixed
  `robot_bringup`. A keyword default that names no launch argument stops the launch.
  `dharma_bringup` declares the stack packages it starts, so a product depends on it alone.
- `dharma_bringup.testing`: `package_defaults()` and `restated()` report the overrides of a
  parameter file that only restate a package default (the package's default file, else its
  configuration field), with an allow list. A product's test runs them against the built stack.
- A product's argument defaults in its `config/bringup.yaml` (optional), for example its
  namespace, with a `sim:` block that only `sim()` reads. A key that names no launch argument, or
  a value of the wrong type, stops the launch. Precedence: the command line, a set environment
  variable (set but empty counts as unset), a keyword argument of the launch call,
  `config/bringup.yaml`, `Options`. In `sim()` the simulator defaults of `site`, `sites_dir` and
  `fiducials` win over the top-level keys; only the `sim:` block changes them.

- `Options.docking` and the launch argument `docking` (default `false`, see Changed): passed to
  dharma_navigation's launch, which starts `docking_node` only when it is `true`; health expects
  `/docking_node` only then. A word other than `true`, `false`, `yes`, `no`, `on`, `off`, `1` or
  `0` is an error, not silently `false`.
- The launch argument `stack_ns` (default empty: the root; `robot` takes it from `STACK_NS` like
  `robot_ns` from `ROBOT_NS`) puts every stack node and the simulator under one namespace: each
  package launch and dharma_sim's runs after `PushRosNamespace`, and health expects the nodes under
  it. The robot driver keeps its own namespace (`robot_ns`), and the odometry gate (`wait_still`,
  the estimator's launch prefix) stays at the root (on Foxy `dharma_odometry`'s launch hands it
  copies for `/odometry_gate`). In `sim` the simulator's FAST-LIO outputs and IMU stay absolute
  (`/Odometry`, `/cloud_registered_body`, `/livox/imu`, as a real robot publishes them, where
  mapping, health and the odometry monitor read them). RViz follows the stack into the namespace
  (dharma_rviz's layout is relative), and reads the robot's topics (`robot_description`, the
  camera image) at the root. A value that is not a ROS namespace stops the launch. The namespace
  separates node names and relative topics only: `/tf`, `/tf_static`, the frames and absolute
  sensor and estimator topics (`/Odometry`, `/cloud_registered_body`, `/livox/imu`) stay shared,
  so two robots on one network still need separate `ROS_DOMAIN_ID`s.
- A robot file whose LiDAR is a 2D `laserscan` gives `lidar_sector_node` `front.k: 1` and
  `safety.k: 1` (one point per ray), so perception starts on it without a stack file override.

### Changed

- `sim()` merges dharma_sim's `config/stack.yaml` (the stack's parameters for the simulated
  robot: PointCloud2 input of `lidar_sector_node`, health's sensors and rules, the dock distance
  and hooks of `docking_node`) after the product's `config/stack.yaml` and before its
  `config/sim.yaml`, so a product's `sim.yaml` only holds what it changes; it still wins.
  `robot()` does not read the file. Under `stack_ns`, health's `sensors.topics` entries for the
  simulator's FAST-LIO outputs (`cloud_registered_body`, `Odometry`, relative in that file) are
  written absolute, where the simulator publishes them, instead of resolving to
  `/<stack_ns>/<name>`, which nothing publishes.
- `robot()` stops when the robot file's LiDAR has a `type` perception does not read; the error
  names the three it reads, `pointcloud2`, `livox_custom` and `laserscan`. Before, another word
  reached perception and perception's own `livox` alias was wired as a PointCloud2 topic.
- Every launch argument default is defined once, as a field default of the typed
  `stack.Options` (through `dharma_utils.config.param`); the declared launch arguments and their
  descriptions are generated from it, and an empty `robot_ns`, `odometry`, `log_level` or
  `fiducials_detector` falls back to the same field. `Options` gains `robot_driver`, and
  `bringup.DEFAULT_ROBOT_NS` is gone (use `stack.Options.robot_ns`).

- The stack's own tag detector by default: `fiducials_detector` defaults to `aruco`
  (dharma_perception `aruco_detector_node`, markers from `site/tags`), as in dharma_perception,
  and health expects `/aruco_detector_node` instead of `/apriltag`. `fiducials_detector:=apriltag`
  still starts apriltag_ros. `stack.FIDUCIAL_NODES` maps each detector to its nodes and replaces
  `DETECTOR_NODES`; `bringup.resolve_choice()` checks the value against the choices of the
  `Options` field and replaces `resolve_detector()`.

- `sites_dir` reaches dharma_navigation as its launch argument, like localization and mapping,
  instead of a `path_loader_node` entry written into the merged parameter file. `sim()` takes its
  default `sites_dir` from dharma_sim (`dharma_sim.utils.files.SITES_DIR`, imported when `sim()`
  runs, so `robot()` does not need dharma_sim); `launch.sim_defaults()` returns the simulator
  defaults.

- A robot file that leaves out a field that must be measured on the robot (`base_height`, the
  footprint and the limits, `dharma_utils.robot.MEASURED`) stops the launch with an error that
  names every missing field (`dharma_utils.robot.require_measured`); before, the nodes started
  with placeholder values. An empty robot file gets this error instead of
  `no robot.* parameters`.
- `sim()` without `robot_params` reads dharma_sim's simulated robot (its `config/robot.yaml`)
  instead of the product's `config/robot.yaml`, so the simulator runs before the product's robot
  is measured. `robot()` still reads the product's file.
- A node section keyed `/**/<node>` (the key of the package defaults, so that a node runs under any
  namespace) or `/<node>` counts as `<node>`: `merge_files()` merges the three keys of one node
  into one `<node>` section, the typo check does not report them, and `testing.package_defaults()`
  and `restated()` read them. The helpers live in the new pure module `params.py`. The merged
  parameter file the launch writes keys every node section `/**/<node>`
  (`params.wildcard_sections()`), because rcl matches a bare `<node>` to `/<node>` only: the
  sections reach the nodes when a product starts the stack under a pushed namespace. Foxy's rcl
  skips `/**/<node>`: there a node reads such a section only through the per-node copy that
  `dharma_utils.ros.launch.parameters()` makes in its package launch. `wait_still` (node
  `odometry_gate`, at the root) gets such copies from `dharma_odometry`'s launch too, so the
  written file names no node by its full name. A process that reads the file outside `parameters()`
  is not covered on Foxy.
- **Breaking:** the robot file describes the robot's inputs (`robot.driver`, `robot.sensors`,
  `robot.odometry` of `dharma_utils.robot`), and `bringup.robot_description(path)` returns the
  profile and the sensors (`robot_profile(path)` still returns the profile). The launch stops,
  naming the parameter, on: more than one LiDAR in `robot.sensors.lidars` (the stack reads one
  LiDAR topic: merge several on the robot side), a section of an unlisted sensor, an unknown sensor
  field, a LiDAR without `topic` or `frame`, `robot.odometry.lidars` or `imu` naming an unlisted
  sensor, a section besides `/**` and `bringup` in the robot file (node overrides go into the stack
  file), and on any parameter in `bringup` (see Removed). The start line names the LiDAR and the
  described odometry method; the launch warns when `robot.driver.namespace` or
  `robot.odometry.method` differ from what it uses.
- **Breaking:** the driver's namespace and topics come from `robot.driver` of the robot file.
  `robot_ns` (`ROBOT_NS`) defaults to empty, which means `robot.driver.namespace`; a set value
  replaces it, also in the robot file the nodes and the simulator get, and the launch warns that
  it differs. Relative topics sit under the namespace, absolute ones (`/cmd_vel`, `/wheel/odom`)
  stay as written. `stack.Wired` carries the resolved topics to `compose()` and
  `battery_health()`, and `launch_utils.resolve()` returns `(Options, Wired, notes)`. An empty
  `cmd_vel_topic` stops the launch; an empty `odom_topic` or `battery_topic` gives navigation
  `/_none/odom` or `/_none/battery` (nothing publishes them) and health no battery entry. The
  robot driver always gets `namespace:=`, an empty one too.
- **Breaking:** `odometry` (`ODOMETRY`) defaults to empty, which means `robot.odometry.method` of
  the robot file: an empty method starts no estimator (as `external`), a robot file that does not
  set it starts `fast_lio` as before. A set value replaces the method, with a warning.
- **Breaking:** `robot()` derives the package parameters from the robot file and the estimator
  preset (`wiring.py`, pure): health's `sensors.topics`, `degradation.rules` and `tf.edges`, the
  estimator's LiDAR and IMU topics, the odometry monitor, gate and leveling IMU, localization's
  frames and cloud, the mapper's cloud and the sector node's input. The preset of
  `dharma_odometry/config/presets/<method>.yaml` sits under the robot file passed as
  `robot_params`. A parameter file that sets a derived parameter wins, with a warning. A stack
  file without `sensors.topics` now watches the described sensors, not `dharma_health`'s
  defaults, and one without `degradation.rules` keeps the package's rules without its sensor
  rules. The launch stops when the description does not fit the preset, when the robot file lists
  no LiDAR, and for an estimator without a preset whose outputs the robot file does not write.
  `dharma_health`'s defaults are read under any of their node keys. `sim()` derives nothing.

- **Breaking:** docking is off unless the product turns it on: `Options.docking` and the launch
  argument `docking` default to `false`, so navigation gets `docking:=false`, no `docking_node`
  starts and health does not expect it. A product with a dock sets `docking: true` in its
  `config/bringup.yaml` (or `sim: {docking: true}` for the simulator only).

### Fixed

- Merging the parameter files treats a dotted name (`goal.distance: 0.75`) and the same name
  nested (`goal: {distance: 0.6}`) as one parameter and writes it once, nested. Before, both
  reached the written file and rcl read the last one in it, so a product's nested `sim.yaml`
  override lost to dharma_sim's dotted `goal.distance`, and a list such as health's
  `sensors.topics` could be extended in the copy that lost.

### Removed

- The `urdf` parameter of the robot file's `bringup` section, which no launch read: the robot or
  its vendor publishes the robot model (`robot_description`, TF), as the stack only receives
  LiDAR data (owner decision 'One LiDAR input'). A `bringup.urdf`, even an empty one, now stops
  the launch, naming it and saying it was dropped; remove it from the robot file.
- **Breaking:** the `launch` and `run` lists of the robot file's `bringup` section, which no
  launch read (owner decision 'Vendor packages'): the vendor's packages (driver, LiDAR driver,
  robot model) live in their own workspace and are started outside the stack, which only reads
  their topics. A `bringup.launch` or `bringup.run`, even an empty list, now stops the launch,
  naming it and saying that the vendor starts its packages itself; remove it from the robot file.
  The launch no longer warns about them. The `robot_driver` argument still starts a driver launch.
- `Include.remappings`: no component used it, and a remapping set by the composition would hide a
  topic name from the README of the package that owns it. A package launch gets its arguments only.
- `stack.ROUTE_NODE` and `bringup.with_sites_dir()`: navigation takes `sites_dir` as an argument.
- **Breaking:** the odometry method `leg_kilo` (owner decision 'drop Leg-KILO'; dharma_odometry
  drops its launch too). `odometry:=leg_kilo` or `robot.odometry.method: leg_kilo` stops the launch
  with `Leg-KILO was dropped: start it yourself and use external`; the methods are `fast_lio` and
  `external`.
