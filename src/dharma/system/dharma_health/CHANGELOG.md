# Changelog

All notable changes to dharma_health. Format: [Keep a Changelog](https://keepachangelog.com), versions
follow [SemVer](https://semver.org).

## [Unreleased]

### Added

- `sensors.relays` (`"<topic>=<relay>"`): a watched topic's rate and header stamps read on a
  light topic that repeats its headers, so the node never takes the topic itself. The finding
  keeps the topic's name (`sensor:<topic>`); its diagnostic values name the relay (`via`).
  Whether the topic itself has a publisher is asked of the graph: without one it reads
  `<topic> not published` as before, a relay nobody publishes reads
  `<topic> not seen: <relay> not published`, and a rate too low names the relay it was measured
  on (`<topic> 0.0 Hz on <relay> (min 5.0)`: published, but the relay repeats none of it). A relay
  of a topic `sensors.topics` does not list is ignored with a start-up warning; a relay listed
  twice or without `=` stops the node. Under dharma_bringup the LiDAR is read on
  dharma_perception's `perception/cloud_preview` (needs dharma_perception with the preview): the
  node no longer copies the S10's 2.5 MB clouds at 10 Hz. `"<topic>=<topic>"` in the product's
  stack file is the old behaviour.

### Changed

- A protective field `STALE` in `control/status` stays an ERROR on `state:control` (status,
  issue line and diagnostic) but is advisory: it no longer lowers `speed_scale`. The mux acts on
  a stale scan by itself at once (AUTO stops, REMOTE stops with `field.in_remote` and creeps at
  `field.remote_degraded_speed` without it); health's 0 held the robot until the next status, up
  to `period_sec` (1 s), after a blip of one scan. A field `BLIND` and the e-stop still ask for 0.
- health_monitor_node spins on rclpy's events executor where rclpy has one (Jazzy;
  `DHARMA_EVENTS_EXECUTOR=0` turns it off).

## [0.4.0] - 2026-12-08

### Added

- `odometry:unwatched`: while the robot file sets `robot.odometry.watch: false` (the explicit
  opt-out of the odometry watch) and the odometry is really unwatched (no odometry topic after
  the fallbacks, or `robot.odometry.rate_hz` 0), the node logs a warning at start and reports a
  standing WARN in `health/status` and diagnostics that says which. An opt-out that still has a
  topic and a rate reports nothing. It is advisory: it
  never lowers the speed (an ERROR would stop a robot whose owner chose to drive that way). Needs
  dharma_utils with `robot.odometry.watch`.

### Changed

- README: Build describes the code layout (pure `core/`, thin `DharmaNode` wrappers), moved from
  the removed `docs/README.md`.
- The short `docs/README.md` is removed: it repeated this README, whose header no longer links it.
- Breaking: nothing is watched by default. `sensors.topics` is empty and `degradation.rules` is
  only `tf:*=0.5`, in the dataclasses and in `config/health_params.yaml`: the defaults named a
  Livox topic and the FAST-LIO odometry topic, which most robots do not have. The Dharma bringup
  (dharma_bringup) derives `sensors.topics` and the `sensor:<topic>` rules of the LiDAR and the
  odometry from the robot description, and watches the driver battery without a rule; a launch
  without that bringup must set them itself. When no watched topic would lower the speed while
  late (no topic, or only topics without a `sensor:<topic>` rule below 1, such as the driver
  battery), the node logs a warning at start-up and reports a `sensor:none` warning in
  `health/status` and diagnostics, so a robot whose LiDAR is not watched is named instead of
  silent. The item never lowers the speed: no rule (not even `sensor:*` or `*`) and no
  `warn_scale` applies to it.

## [0.3.0] - 2026-12-07

Foxy support: ROS 2 Foxy (Ubuntu 20.04, Python 3.8) next to Humble and Jazzy.

### Added

- Stale odometry check (`odometry:<topic>`): the node watches one odometry topic
  (`odometry.topic`, else `robot.odometry.topic`, else the driver's `odom` from `robot.driver`,
  which is what the Dharma template watches) by the time since its last message. Silent longer than `odometry.stale_warn_sec` (default
  0.5 s) is a warning; longer than `odometry.stale_error_sec` (default 2.0 s) is an error, so
  `speed_scale` drops to 0, AUTO stops and the robot holds until odometry returns. Nothing
  received is a warning during the start-up grace and an error after it. On by default
  (`odometry.enabled`), as the owner decided on 2026-12-06: before, a silent odometry only
  showed as a sensor rate warning while the robot kept driving on its last pose.
- Driver contract check (`driver:cmd_vel`, `driver:odom`, `driver:battery`): from `robot.driver`
  the node checks that a driver subscribes the command topic and publishes odometry and battery,
  that every endpoint uses the expected type, and that the QoS of every publisher serves every
  subscription. A broken contract is a warning during the start-up grace and an error after it,
  so a driver on another topic or with another type stops the robot with a named reason instead
  of leaving it standing still in silence. A topic name the graph rejects is reported on its
  `driver:` item instead of stopping `health/status`. New parameter `driver.enabled`, default
  `false`, so existing robots behave as before until the bringup takes the driver topics from
  `robot.driver`. Before turning it on, `robot.driver.namespace` must match the driver's
  namespace (today `ROBOT_NS`) and a robot without a battery topic must set
  `robot.driver.battery_topic: ''`.
- The health monitor runs under a namespace: `config/health_params.yaml` keys its section
  `/**/health_monitor_node`, and `health.launch.py` passes the namespace that `PushRosNamespace`
  set to `dharma_utils.ros.launch.parameters`, so the defaults reach
  `/<namespace>/health_monitor_node` on Foxy, Humble and Jazzy (on Foxy through a copy of the
  defaults under the node's full name). Launched at the root nothing changes.
- `console.py` (entry point `dharma.console`): the nodes and their configurations for the
  Dharma console's menuconfig (dharma_console).
- README: how the `clock:ntp` check is turned on and what it needs (chrony from the Dharma
  template's `scripts/setup.sh install timesync`).

### Changed

- Tidy-up: one-line docstrings (the details are in this README). No change in behaviour.
- Every module starts with `from __future__ import annotations`; ruff targets Python 3.8.
- Launch uses `dharma_utils.ros.launch.node`: respawn and `--log-level` where the distro has them
  (on Foxy a crashed node stays down).
- `tf2_ros_py` test dependency on Humble / Jazzy, `tf2_ros` on Foxy.
- CI matrix Foxy, Humble and Jazzy.
- `test/test_style.py` also runs `check_manifest` from `dharma_utils.testing`: an import that
  `package.xml` does not declare fails the suite. The manifest already declared everything.
- Launch uses `dharma_utils.ros.launch.parameters` for the parameter files and `use_sim_time`
  instead of its own parsing. Two behaviour changes come with it: `use_sim_time` takes the words
  of `dharma_utils` (`on` is now true), and a word that is not a boolean (`use_sim_time:=maybe`)
  fails the launch instead of meaning false. A set `robot_params` or `params_file` that does not
  exist still fails the launch, now with `parameter file <path> does not exist`; a `~` in it is
  expanded.

### Fixed

- A TF edge that stopped being published warned until the node restarted: with the rule
  `tf:*=0.5` a tag frame that left the camera view halved the speed for good. A stopped or
  missing edge is now a finding for the edges of `tf.edges` only; other edges are watched
  while they are published.
- The `tf:chain <odom>-><base>` check only asked whether a transform existed. It now warns
  when the transform is older than `tf.max_age_sec`, so a stopped odometry is reported
  without listing its edge.
- Foxy: launch arguments win over entries under the node's name in params files (Foxy's rcl
  applies those over the `/**` dict of the launch file); `dharma_utils.ros.launch.node_overrides`.
- Foxy: watched topics resolve without `Node.resolve_topic_name`
  (`dharma_utils.ros.compat.resolve_topic_name`).
- Foxy: a namespaced monitor hears `/tf` and `/tf_static` (`DharmaNode.tf` of dharma_utils;
  Foxy's own listener used `<ns>/tf`).
- No numpy 1.14 `invalid value` warnings for NaN sectors of the safety scan.
- Node test fixtures use `compat.init` / `compat.try_shutdown`.

## [0.2.0] - 2026-10-23

### Added

- Typed `health/status` (`dharma_interfaces/HealthStatus`: level, issues, `speed_scale`) for the
  control mux (`use_health_limit`), and `diagnostics` with one status per checked item (H1).
- Header stamp age per topic, read from the raw bytes, with the clock offset (negative age)
  case (H1).
- TF diagnosis: age of every dynamic edge, telling a source clock offset from load or a stopped
  publisher; the `robot.frames` odom -> base chain (T1-T5).
- Optional NTP offset from `chronyc tracking` (`clock.*`, off by default).
- Safety scan check (stale or blind is an error) and typed odometry, localization and control
  states.
- Degradation rules (`degradation.rules`): warnings request a speed scale, errors 0.
- Typed, validated parameters in sections (`sensors`, `system`, `nodes`, `state`, `tf`, `clock`,
  `degradation`) and the shared `robot.*` profile; `extra_checks` from entry points.
- Launch arguments `robot_params`, `use_sim_time`, `log_level`; the node respawns.
- Unit tests for every check family, node and launch tests, style test, shared tooling and CI.

### Changed

- Package split into `core/` (pure checks and report) and a thin `DharmaNode`.
- Expected nodes are fully qualified names, matched with their namespaces (#13).
- Thermal zones are read from a whitelist of types (CPU, GPU, Tj, x86 package) (#17).
- Diagnostics on `diagnostics` (was `health/diagnostics`), named `health: <item>`.
- Empty launch arguments never override parameter files; missing files fail the launch.
- Depends on dharma_utils and dharma_interfaces; deps.repos at main.

### Fixed

- Health OK while not localized: localization `NONE` is a warning (#9).
- Missing-node check ignored namespaces (#13).
- Unreadable thermal zone, memory or disk reported OK; now "unreadable" warnings (#17).
- A topic at the right rate with old stamps passed (H1).
- Empty rate windows and empty scans handled without division by zero.

### Removed

- The JSON `std_msgs/String` status and the string states it parsed (H1).
- `bridge/protective_field` and `bridge/estop_engaged` inputs (now `control/status`).
- `robot_ns` / `{robot_ns}` topic templates, `diagnostics_topic`, `status_prefix`.
- ament_flake8 / ament_pep257 / ament_copyright tests and `test_node_members.py`.

## [0.1.0] - 2026-10-18

### Added

- Split out of Molly (with the Pashupati history it grew from) as part of the Dharma stack.

### Changed

- Packages renamed `molly_*` → `dharma_*`; default paths under `~/dharma` and `~/.dharma`.
