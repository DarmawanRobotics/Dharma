# Changelog

All notable changes to dharma_odometry. Format: [Keep a Changelog](https://keepachangelog.com), versions
follow [SemVer](https://semver.org).

## [Unreleased]

### Changed

- odometry_monitor_node reads a topic once when `odom_topic` and `leg_odom_topic` resolve to it
  (the S10: both `/s10/odom`, 48 messages a second): one subscription, depth 20, feeds the pose
  checks and then the speed test. Different topics keep a subscription each.
- odometry_monitor_node listens to `/tf_static` only (`TF_DYNAMIC = False`): the IMU mount it
  rotates by is a URDF transform, and with `robot.odometry.urdf_frame` empty it creates no TF
  listener at all. It spins on rclpy's events executor where rclpy has one (Jazzy;
  `DHARMA_EVENTS_EXECUTOR=0` turns it off).

## [0.4.0] - 2026-12-08

### Breaking

- No sensor and no estimator in the defaults (sensors design, A2 and A3). `method` defaults to
  `external` (was `fast_lio`); `fast_lio` is no longer an `exec_depend`, so a product that runs
  FAST-LIO builds it itself. `imu_topic` of `odometry_gate` and `odometry_monitor_node` and
  `odom_topic` default to empty (were `/livox/imu` and `/Odometry`); the bringup hands them over
  from the robot file and the estimator preset. `restart.at_origin` (default `false`, was `true`)
  is turned on by the FAST-LIO preset. With an empty `odom_topic` the monitor reports `LOST` and
  names the parameter; with an empty `imu_topic` `wait_still` starts the estimator at once with a
  warning. Migration: `method:=external` (the way off Leg-KILO in 0.3.0) has no preset, so its
  monitor no longer watches `/Odometry`: set `odometry_monitor_node.odom_topic` to the
  estimator's output in the robot or params file, and `restart.at_origin: true` if the estimator
  restarts at the identity pose.
- `odometry.launch.py` loads the preset of the method (`config/presets/<method>.yaml`) after the
  defaults and before `robot_params`, so `method:=fast_lio` without the bringup still watches
  `/Odometry` (now in the preset) and keeps the origin restart rule. For a preset with
  `needs_imu: true` the launch passes `--require-imu` to `wait_still`, which then exits with 78
  (`EX_CONFIG`) instead of starting the estimator unchecked when `imu_topic` is empty; `wait_still:=false`
  starts it unchecked on purpose. On Foxy the gate gets a `/**` copy of the preset like the other
  parameter files.

### Added

- Odometry methods are declared, not coded in `odometry.launch.py`: one YAML descriptor per method
  (`config/methods/<name>.yaml`: the estimator's package, executable, node name, parameter file,
  the launch argument that replaces it, the parameter `save_map` sets, remappings, its preset and
  the `robot.odometry` values it publishes) and the registry `dharma_odometry.methods`
  (`discover`, `load`, `lookup`). Another package adds a method with an ament resource index
  entry of type `dharma_odometry_methods` whose lines name its descriptor files or directories;
  this package registers `config/methods/` that way. A descriptor with an unknown key, a missing
  file, a name registered twice or a `publishes` value that differs from its preset fails with
  the file named. No estimator becomes a dependency.

### Changed

- FAST-LIO's parameter file moved from `config/fast_lio.yaml` to `config/estimators/fast_lio.yaml`,
  next to `config/methods/` and `config/presets/`; the `fast_lio` descriptor's `params_file`
  follows. A product that names the installed file by path updates it; `fast_lio_params_file`
  is unchanged.
- README: Build describes the code layout (pure `core/`, thin `DharmaNode` wrappers), moved from
  the removed `docs/README.md`.
- The short `docs/README.md` is removed: it repeated this README, whose header no longer links it.
- `dharma_odometry.methods.discover()` reads the ament index once per process and
  `AMENT_PREFIX_PATH` and returns a copy; the launch file and the bringup ask for the registry
  several times per start. A broken descriptor is not cached and fails every call.
- The tests check behaviour, not prose: `test/unit/test_changelog.py` is now
  `test/unit/test_shipped.py` without its CHANGELOG checks, and `test/unit/test_docs.py`, which
  read the README, is gone. The defaults it stood for (`method` `external`, an empty
  `odom_topic`) are checked in `test/ros/test_launch.py`, which now also checks that the launch
  reads the method's preset.

- `config/methods/external.yaml` says what the robot file must write for `external`:
  `robot.odometry.rate_hz`, for `mode: bridge` the frames, and the topic (empty: the driver's
  `odom_topic`); dharma_bringup's `robot.launch.py` stops without them unless
  `robot.odometry.watch` is false.

- `odometry.launch.py` starts the estimator its method's descriptor names instead of branching on
  `fast_lio`. `fast_lio` and `external` start the same nodes with the same parameters and
  defaults (`external` stays the default, `$ODOMETRY` still sets it), the preset comes from the
  descriptor, and `fast_lio_params_file` is now declared from the descriptor's
  `params_argument`. An unknown method fails with the list of registered methods; the module
  constants `METHODS` and `FAST_LIO` are gone (`methods()` returns the registry).

### Fixed

- A start that `wait_still` refuses (exit 78: the method needs an IMU and `imu_topic` is empty) is
  no longer respawned every 3 s forever. The gate would refuse it on every try, so the estimator
  node's exit handler stops its respawn on exit code 78 and logs why; any other exit respawns as
  before. Without the gate (`wait_still:=false`) nothing changes. The refusal code is 78
  (`EX_CONFIG` of sysexits.h), not 2 as first written, so an estimator that exits with 2 by
  itself is still respawned.
- The console takes the estimator nodes and their parameter files from the method registry instead
  of naming `fastlio_mapping_node` and `config/fast_lio.yaml` as defaults. A method registered by
  another package shows up too.
- `odometry_monitor_node`'s docstring and the `save_map` argument no longer name FAST-LIO's
  `/Odometry` or map as the default: the monitor reads `odom_topic`, `save_map` sets the
  `save_map_parameter` of the method. The README no longer says that Foxy's launch cannot respawn.
- `wait_still` no longer hangs on Foxy when a newer distro shares the `ROS_DOMAIN_ID`. With a
  Jazzy node subscribed to `/rosout` and `/parameter_events` on the same domain, Foxy's
  `destroy_node` blocked for good while it destroyed the gate's publishers and subscriptions
  (20 of 20 releases hung). The gate now tears nothing down: on release it marks every file
  descriptor above stderr close-on-exec and execs the command, so the command gets no DDS socket,
  shared memory lock or log file of the gate. When it does not release, it exits with
  `os._exit`, without rclpy's atexit teardown. Exit codes stay: 130 on SIGINT or SIGTERM, 78 when
  refused, and 1 on an error; the command never runs in those cases. Other nodes see the gate's
  participant until its DDS lease runs out.
- `wait_still` could hang on Foxy after Ctrl-C while it held the odometry start. Foxy's rclpy
  installs its own SIGINT handler when an executor is created; that handler triggers guard
  conditions from inside the signal handler and can deadlock the process. The gate now installs
  its own SIGINT handler again once its executor exists. Its SIGINT and SIGTERM handlers only set a
  flag that the spin loop checks every 0.1 s, so no exception is raised inside rclpy either. Both
  signals still exit with 130 and the command never runs.

## [0.3.0] - 2026-12-07

Foxy support: ROS 2 Foxy (Ubuntu 20.04, Python 3.8) next to Humble and Jazzy.

### Changed

- The node sections of `config/odometry_params.yaml`, `config/fast_lio.yaml` and
  `config/presets/fast_lio.yaml` are keyed `/**/<node>` instead of `<node>`, so the defaults
  reach `odometry_gate`, `odometry_monitor_node` and `fastlio_mapping_node` when the stack runs
  under a namespace; before, a namespaced node got none of them. A reader of these files looks
  for the new keys. Foxy matches only `/**` and a node's full name, so on Foxy
  `odometry.launch.py` hands every node, the `wait_still` gate (at the root namespace) included,
  its own `/**` copy of each parameter file (defaults, robot, params, site) with the node's
  `/**/<node>` sections resolved in file order. The launch arguments are written under the
  node's full name, so they still win on Foxy. Needs dharma_utils with the per-node Foxy copies
  of `ros.launch.parameters` (dharma_utils #28).
- Tidy-up: one-line docstrings (the details are in this README). No change in behaviour.
- `from __future__ import annotations` in every module; ruff targets Python 3.8.
- `wait_still` uses `dharma_utils.ros.compat` (`init`, `try_shutdown`, `ExternalShutdownException`)
  and turns SIGTERM into an interrupt, so SIGINT and SIGTERM exit with 130 on every distro.
- Launch reads its booleans and assembles its parameters with `dharma_utils.ros.launch`
  (`boolean`, `sim_time`, `parameter_files`, `parameters`) instead of its own `truthy`. Two
  behaviour changes come with it: a word that is not a boolean (`use_sim_time`, `save_map`,
  `wait_still`, `respawn`; `ture`, `enabled`) fails the launch with the
  argument's name, where it was read as false before; a set parameter file that does not exist
  (`robot_params`, `params_file`, `site_config`) still fails the launch, and the message now
  names the file instead of the argument.
- Launch uses `dharma_utils.ros.launch.node`: `--log-level` on every distro, respawn where supported.
- Tests use `dharma_utils.ros.compat.init` / `try_shutdown` and `dharma_utils.math.default_rng`.
- CI: Foxy in the build and test matrix.

### Removed

- BREAKING CHANGE: the Leg-KILO estimator (owner decision, 2026-12-06: it ran only as a plain
  LIO and was commented out of the stack's `external.repos`). `method:=leg_kilo` now fails the
  launch with a message that names `method:=external`; the launch arguments
  `leg_kilo_config_file` and `leg_kilo_viewer` and `config/leg_kilo.yaml` are gone, and CI no
  longer skips the `legkilo` rosdep key. Migration: switch to `method:=fast_lio`, or start
  Leg-KILO (or any other estimator) from your own launch file and pass `method:=external`, so
  this launch runs only the monitor on its `/Odometry`; the `wait_still` gate then does not hold
  that estimator.

### Added

- `config/presets/fast_lio.yaml`: FAST-LIO's facts as an estimator preset (sensors design,
  section 2.4). The `preset` section says which node and parameters take the LiDAR and IMU
  topics, the input type `config/fast_lio.yaml` expects, one LiDAR and an IMU needed; the `/**`
  section gives `robot.odometry` (`mode: bridge`, `/Odometry` at 10 Hz, `camera_init -> body`,
  `/cloud_registered_body`). Installed with the package; nothing reads it yet.
- Restart rules as parameters of `odometry_monitor_node`, so the restart detector follows the
  estimator: `restart.at_origin` (default `true`, as before) makes a pose back at the origin
  after a gap or a jump a restart; `restart.after_gap` (default `false`) makes any pose after a
  gap of `restart.gap_sec` a restart, for an estimator that starts over wherever it is. The
  FAST-LIO preset sets both in an `odometry_monitor_node` section. No change with the defaults.
- `console.py` (entry point `dharma.console`): the nodes and their configurations for the
  Dharma console's menuconfig (dharma_console).
- Trip meter in `odometry_monitor_node`: `odometry/trip` (`TripStatus`, latched) with the
  distance, moving time, current, average and top speed since the last reset
  (`odometry/trip_reset`), kept across restarts in `trip.file`.
- Test: `package.xml` declares every module the package and its tests import, and nothing
  unused (`dharma_utils.testing.check_manifest` in `test/test_style.py`).
- Test: SIGINT / SIGTERM while `wait_still` holds the start exit 130 without running the command.

### Fixed

- On Foxy a `/**/odometry_gate` section in the robot, params or site file did not reach the
  `wait_still` gate: only the defaults were rewritten for Foxy, the other files were passed as
  written and Foxy matches only `/**` and full names. Every file now goes through
  `dharma_utils.ros.launch.parameters` for `odometry_gate`, so on Foxy the gate gets a copy of
  each with its section resolved in file order; the site file still wins.
- A tilted or upside-down IMU held the start forever (`wait_still`: "tilted 180.0 deg") and made
  the monitor report odom tilted, because both took the IMU axes for the estimator body axes.
  With `robot.odometry.urdf_frame` set, they now rotate every IMU sample into that frame by the
  TF of the IMU frame (`robot.sensors.imu.<name>.frame`, or the message `frame_id`). While that
  TF is missing the samples are not used: `wait_still` holds and names the transform, the
  monitor measures no tilt. With `urdf_frame` empty (the default) nothing changes.
- A jump of the estimator that did not end at the origin never sent `odometry/restarted`, so
  localization kept a `map → odom` of the old frame. A step the robot cannot have made
  (`jump.*`, against `robot.limits` and the time between the two stamps) sends it now, wherever
  it ends; a pose back at the origin after a gap and a stamp going back send it as before. A
  jump keeps the measured tilt, as before: only a restart forgets it. Still not seen: an
  estimator that starts over away from the origin after a silence, at a pose the robot can have
  reached meanwhile (the README lists the breaks without a signal under "Jump and restart").
- Foxy: `save_map:=` (FAST-LIO `pcd_save.pcd_save_en`), `leg_odom_topic:=` and `use_sim_time:=`
  lost against the node sections of the defaults files; the launch passes them with
  `dharma_utils.ros.launch.node_overrides`.

## [0.2.0] - 2026-10-23

### Added

- Typed `odometry/status` (`dharma_interfaces/OdometryStatus`: state, speed, tilt, message).
- Speed residual test against the robot odometry: chi^2 from the sensor variances with a CUSUM.
- Tilt of the body in odom while standing still; DEGRADED when odom is tilted against gravity.
- Typed, validated parameters (`restart.*`, `jump.*`, `speed.*`, `tilt.*`) and the shared
  `robot.*` profile (the jump limit follows `robot.limits`).
- Launch arguments `robot_params`, `use_sim_time`, `log_level`.
- Unit tests for the core, node tests, launch tests, style test, shared tooling and CI.

### Changed

- Package split into `core/` (pure) and thin `DharmaNode` nodes; wait_still decides in the core.
- wait_still starts the estimator at most 3 deg tilted (was 8).
- Leg-KILO starts gravity-aligned (`init_type: 2`).
- A jump is LOST (was degraded).
- `leg_odom_topic` defaults to off; the product sets its robot odometry topic.
- Empty launch arguments never override parameter files; the estimator respawns by default.
- Depends on dharma_utils; deps.repos at main.

### Fixed

- Estimator allowed to start tilted up to 8 deg (O1).
- Turning in place near the start pose reported as a restart (#7).
- `extrinsic_est_en: true` for the factory-calibrated Mid-360 IMU (#8).
- A mistyped `site_config` silently ignored; missing parameter files now fail the launch (#17).

### Removed

- `route_recorder_node` (moves to dharma_mapping) and its launch arguments (#3, #15).
- The `localization:=true` include and the dependency on dharma_localization.
- Status strings on `odometry/status`.
- ament_flake8 / ament_pep257 / ament_copyright tests and `test_node_members.py`.

## [0.1.1] - 2026-10-18

### Added

- CI builds and tests on ROS 2 Humble and Jazzy.
- `docs/` with a short overview.

### Changed

- README without product leftovers.

## [0.1.0] - 2026-10-18

### Added

- Split out of Molly (with the Pashupati history it grew from) as part of the Dharma stack.

### Changed

- Packages renamed `molly_*` → `dharma_*`; default paths under `~/dharma` and `~/.dharma`.
