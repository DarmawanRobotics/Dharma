# Changelog

All notable changes to dharma_localization. Format: [Keep a Changelog](https://keepachangelog.com), versions
follow [SemVer](https://semver.org).

## [Unreleased]

### Changed

- Mode bridge reads `leveling.imu_topic` only while it levels: the subscription is released
  once the bridge is up and made again by an odometry restart. Kept for good, the 200 Hz IMU
  of an S10 woke the node's four threads 200 times a second for samples it dropped.

### Added

- `localization/record_tag` (`dharma_interfaces/RecordTag`: frame, timeout_sec -> success,
  message, circular, map pose `x`, `y`, `z`, `yaw`, `samples`, `std_m`, `std_yaw`): records one
  declared tag alone, for the app's `record_tag`. It reads the tags file again first (a tag
  declared since is known; never a file another `load_tags` replaced meanwhile), waits up to
  `tag.record_wait_sec` (new, 10 s, 0..20) for the tag's first detection, records it over
  `tag.record_duration_sec` from there (from the node's clock when that stamp is older) with the
  quality rules of `record_tags`, and saves it. `timeout_sec` > 0 shortens the wait so that the
  answer comes 1 s before it (too short for the recording itself: refused). Refused while not
  `LOCALIZED`, for the tag `map -> odom` came from (`circular` true), and for a frame the file
  does not declare; nothing in view:
  `<frame> not in view closer than <tag.max_distance_m> m within <wait> s`.
- Localization on the charging pile (`dock.*`, off by default): with `dock.enabled` the robot
  resting on its pile is the site's docked pose (`<site>/dock_pose.json`, kept by
  site_manager_node). The node reads the driver's `charge_state` (`dock.charge_state_topic`) and
  `site/status`; the robot rests on the pile while the word is `charging` (never
  `line_charging`, a cable), a publisher is behind it and the odometry is fresh and still for
  `dock.settle_sec` (`dock.still_m`, `dock.still_deg`); an odometry silence of up to 1 s pauses
  the settle window without ending the stay, a longer one ends it. Each settled window localizes
  explicitly from the docked pose (source `dock`), always while `NONE` and while localized
  within `dock.max_correction_m` and `dock.max_correction_deg` (or 3 sigma; a `carried_over`
  pose however far); a larger correction is refused once per stay with an error and a status
  message (until the stay ends), one above `dock.warn_m` or `dock.warn_deg` warns. The docked
  pose applies only while `site/status` names the site of the active tags file. A pose
  estimate, `localization/start` or `assume_origin` while `charge_state` is `charging` holds
  until it is no longer `charging`; `localization/reset` on the pile localizes from it again.
- The docked pose is recorded through `site/set_dock_pose` the first time the robot rests on its
  pile localized at a site without one (`dock.auto_record`; sigmas at most
  `dock.record_max_sigma_xy` and `dock.record_max_sigma_yaw_deg`, never from the docked pose
  itself or a carried-over pose), and by `localization/record_dock_pose` (refused with a reason
  away from the pile, while settling, not localized or uncertain, or while localized from the
  docked pose itself or a carried-over pose).
- With `assume_start_origin` and `dock.enabled` the start waits for the pile (`site/status` and
  the site's tags file, then `charge_state` for at most `dock.start_wait_sec`; without a
  deadline for a settled window while `charging`, and while `docking` or `error`): on the pile
  it localizes from the docked pose, or starts the map at the robot (`map → base_link` =
  identity) and records `0, 0, 0` when the site has none; off the pile it stays `NONE` when the
  site has a docked pose and takes map = odom as before when it has none, but not after an
  odometry restart. An explicit localization meanwhile cancels the decision.
- The pose is kept over a short odometry restart (`dock.carry_*`, with `dock.enabled` in mode
  `topic`): an `odometry/restarted` after a silence of 0.5 s to `dock.carry_max_gap_sec` (30 s;
  `0`: off), with the robot localized and still before it (`dock.carry_max_speed`,
  `dock.carry_max_turn_deg_s`), sets `map → odom` from the last `map → base_link` and the first
  odometry after the silence, its covariance grown by `dock.carry_sigma_xy` and
  `dock.carry_sigma_yaw_deg`. Source `carried_over`, a warning and a status message; the next
  rest on the pile re-anchors it. The silence is the restart's own: still open (the restart
  resets and carries at the first odometry, within 5 s) or ended at most 1 s before the restart;
  an older silence of the old odometry (a link stall), two silences or none (a jump) reset, and
  so does a restart while `charge_state` is or was `docking`, `undocking` or `error` (the robot's
  charge task moves it). The carry reads the odometry messages, not TF. Any other restart resets
  as before, its status naming why the pose was not carried over.
- `Localizer.localize` takes the status message; `Localizer.origin_at_robot` starts the map at
  the robot (source `dock_origin`, not `origin`: map = odom) and `Localizer.carry_over` keeps it
  over an odometry restart. `DockSource` (`core/sources`) turns the docked pose into a
  measurement.

### Changed

- Mode `topic` looks up its own `odom → base_link` in a buffer of its own that keeps what it
  broadcasts, no longer through a `/tf` listener that read it back. The node reads `/tf` and
  `/tf_static` only for tag detections, scan matching and modes `tf` and `bridge`. On the S10
  (mode `topic`, no surveyed tag, no scan matching) it stops taking about 78 `/tf` messages a
  second: estimated 11 to 12 % of an A76 core.
- The tag poll (`tag.update_hz`) runs only while a tag is looked for: with surveyed tags, or while
  `record_tags` records. `load_tags` and `record_tags` start it; it stops itself at its next run
  once no tag is looked for. A cancel from their callback groups could meet the executor's take
  of the timer, which rclpy on Foxy turns into an error that ends the node.
- The tag input skips the TF scan of the detections when it looks for no tag.
- `record_tags` (and `record_tag`) saves a pose only for a tag the file still holds as it was
  when the recording started (frame, id, family, size), in one read and one write under the
  site manager's lock (dharma_utils `io.locked`, `io.write_tag_poses`). A tag deleted, moved to
  another id or resized meanwhile is left out
  (`<frame> not saved: deleted or changed in the tags file meanwhile`; nothing else saved: the
  recording fails), so no pose-only entry without a declaration comes back. A recording no
  longer creates a missing tags file.

## [0.4.0] - 2026-12-08

### Changed

- `estimator.motion_step_m`, `estimator.motion_step_deg` and every `scan_match.*` and `leveling.*`
  parameter are read-only after start. The node read them only once, so `ros2 param set`
  accepted a change that did nothing; it now refuses it. Set them in a params file instead.
- README: the Parameters section names `core/config.py` as the reference of every parameter (from
  the removed `docs/README.md`).
- The short `docs/README.md` is removed: it repeated this README, whose header no longer links it.
- **Breaking:** no estimator frames, IMU topic or cloud topic in the defaults. `lio_odom_frame`,
  `lio_body_frame`, `imu_frame`, `leveling.imu_topic` and `scan_match.cloud_topic` default to
  `""` (they were `camera_init`, `body`, `livox_imu_frame`, `livox/imu` and
  `cloud_registered_body`); the bringup derives them from the robot description. In mode
  `bridge` an empty frame keeps the bridge down: the node logs an error and `localization/status`
  stays `NONE` with a message that names the empty parameters. An empty `leveling.imu_topic`
  turns leveling off with a warning (the bridge goes up unleveled at once), and an empty
  `scan_match.cloud_topic` turns scan matching off with an error instead of failing at start. A
  robot started without the bringup sets these values itself.

### Fixed

- The "tag rejected" warning is logged only for a detection the gate refuses now. A detection
  skipped later (`min_interval_sec`, `auto_correct` off, recording) repeated the last rejection.
- The node no longer logs `map->odom from a tag` at INFO at every tag poll (0.5 s) while the robot
  stands at a tag. A tag correction is logged at INFO when localization starts from a tag, when
  another tag corrects, or when the same tag corrects again after 30 s; the others go to DEBUG.
  `localization/status` still names the tag of the last correction as its source.
- `localization/status` no longer goes back to an older state. The 1 Hz status timer read the
  state under the lock but published after releasing it, so a status read just before an odometry
  restart or a reset could be published after the newer `NONE` and stay latched until the next
  tick. The status is now read and published under the same lock.
- On Jazzy the node no longer runs its timers at a fraction of their rate. Its IMU, restart and
  pose estimate subscriptions had rclpy's default QoS event handlers, which busy-wake its
  four-thread executor; `DharmaNode` now creates subscriptions without them. The in-process test
  harness listens to TF through `GlobalTfListener` instead of `tf2_ros.TransformListener` for the
  same reason.

## [0.3.0] - 2026-12-07

Foxy support: ROS 2 Foxy (Ubuntu 20.04, Python 3.8) next to Humble and Jazzy.

### Added

- `robot.odometry.mode: topic`: the node subscribes the `nav_msgs/Odometry` of
  `robot.odometry.topic` (empty: the driver's odometry, `/robot/odom` by default) and broadcasts
  its pose as `odom → base_link` at the message stamp. No static bridge and no IMU, as in mode
  `tf`. With no topic at all the node refuses to start and names `robot.odometry.topic`. Wheel
  odometry published only as a topic is now usable. A message with a non-finite position or an
  orientation that is not a unit quaternion (an unset, all-zero one included) is dropped with a
  warning instead of reaching `/tf`. When no valid message has arrived for 5 periods of
  `robot.odometry.rate_hz` (1 s when it is `0`), the odometry is stale: the node logs an error,
  stops tracking until it resumes instead of tracking the last pose, and `localization/status`
  reports `UNCERTAIN` (`NONE` while not localized) with a message that names the topic.
- `robot.odometry.mode: tf` (from the robot description): the robot's own `odom → base_link` on
  TF is the odometry. The node then publishes no static bridge and subscribes no IMU, so
  `base_link` no longer gets a second parent. `bridge` stays the default and behaves as before.
  The odometry inputs live in `utils/odom_input.py`.
- `console.py` (entry point `dharma.console`): the nodes and their configurations for the
  Dharma console's menuconfig (dharma_console).

### Changed

- The default of `sites_dir` is `dharma_utils.io.SITES_DIR`, the one place that names
  `~/dharma/map` for localization, mapping and navigation, and config/localization.yaml no
  longer restates it. The value is unchanged.
- Tidy-up: one-line docstrings (the details are in this README). No change in behaviour.
- `from __future__ import annotations` in every module; ruff targets Python 3.8.
- `Samples` alias with `typing.List` / `typing.Tuple` (runtime generics need Python 3.9).
- Launch uses `dharma_utils.ros.launch.node`: `--log-level` on every distro, respawn where supported.
- Tests use `dharma_utils.ros.compat.init` / `try_shutdown` and `dharma_utils.math.default_rng`;
  no `zip(strict=)` or dict union.
- package.xml: `tf2_ros_py`, or `tf2_ros` on Foxy.
- CI: Foxy in the build and test matrix.

### Removed

- The parameter `tag.camera_frame`: the camera of a detection is the TF parent of the tag frame,
  and `base_link → camera` is looked up for that parent. A tag under a second camera, or under
  `base_link` as the simulator publishes it, now localizes without configuration. A tag frame
  that is only static is no longer taken as a detection.
- The parameters `tag.frames` and `tag.marker_size`: the site's tags file holds both facts. A
  parameter file that still sets them gets the warning of an unknown parameter.
- The `sources` plugin registry in `core/sources/__init__.py`: it was filled and never queried,
  because the node builds its inputs directly. Construct `TagSource`, `PoseEstimateSource` or
  `ScanMatchSource` instead. No change in behaviour.
- `leveling.tilt_angle` and `Measurement.valid`: only the tests called them. A new test,
  `test/test_dead_code.py`, fails when a function, class or method of the package has no
  caller outside the tests. No change in behaviour.

### Fixed

- Leveling turns each IMU sample into the axes of `imu_frame` by the static TF from the sample's
  header frame. Before, the samples were taken as already in those axes, so an IMU publishing in
  a rotated frame (upside down, for example) gave a start tilt near 180 degrees and odom was never
  leveled. A sample whose frame has no TF to `imu_frame` is now ignored with a warning; an empty
  frame or `imu_frame` itself is used as before. So the IMU's header frame must be in the URDF
  (`livox_frame` for `livox_ros_driver2`); without it the bridge goes up unleveled after
  `leveling.timeout_sec`, and the "odom not gravity-aligned" warning names the missing frame.
  Only this leveling is fixed: the still-start gate of `dharma_odometry` still takes IMU samples
  as body axes.
- `record_tags` records the tags the active tags file declares, and the RViz plate of each tag
  has the size the file declares. Before, the frames came from `tag.frames` and every plate had
  `tag.marker_size`, so a site whose tags differed from the parameters recorded nothing for its
  own tags and drew wrong plates. The file is read with dharma_utils `read_site_tags`; a declared
  tag without a pose is recorded but does not localize, and recording keeps every declaration
  (`id`, `family`, `size`, `role`). With no declared tag, `record_tags` is refused with a message
  that says so. Each existing site needs its tags declared in `tags.json` once.
- Topic names are relative, so the node runs in a namespace: it subscribed to `/map` and
  `/initialpose` and, by default, to `/livox/imu` and `/cloud_registered_body` whatever its
  namespace, so two robots shared one map, one pose estimate, one IMU and one cloud. The names
  are now `map` and `initialpose`, and the defaults of `leveling.imu_topic` and
  `scan_match.cloud_topic` are `livox/imu` and `cloud_registered_body`. In the root namespace
  nothing changes. `/tf` and `/tf_static` stay global. The README lists what a bringup remaps for
  RViz and for FAST-LIO, and how to key a parameter file for a node in a namespace: a file keyed
  by the plain node name (`localization_node:`) does not reach it, `/**` or the full name does.
- package.xml declares what the package imports: `ament_index_python` (used by the launch file)
  is added, and `python3-scipy`, which nothing here imports, is gone (dharma_utils declares it
  for its own use). `test/test_style.py` checks this with `dharma_utils.testing.check_manifest`,
  so `rosdep install` alone gives what the package needs.
- The launch file builds the node's parameters with `dharma_utils.ros.launch.parameters`
  (`boolean`, `sim_time`, `parameter_files`) instead of parsing booleans and assembling the list
  itself. Two behaviour changes come with it: `use_sim_time:=` with a word that is not a boolean
  (for example `maybe`) now stops the launch with an error instead of meaning false, and a
  `robot_params:=` or `params_file:=` that does not exist stops the launch instead of being
  passed on to the node. `use_sim_time:=on` now means true, as in every other package (it
  meant false here).
- config/localization.yaml is keyed `/**/localization_node` instead of `localization_node`, so
  its defaults reach the node under a namespace (for example `/robot1/localization_node`).
  Before, rcl dropped the section there and the node started from the defaults in the code. On
  Foxy, which matches only `/**` or the full name, `dharma_utils.ros.launch.parameters` hands
  the node its own copy of each file keyed `/**`, so a `robot_params` or `params_file` keyed
  `/**` or `/**/localization_node` beats the defaults there too. The launch arguments come
  last and still win over every file. On Foxy a file that keys the node both
  `/**/localization_node` and `/<ns>/localization_node` stops the launch with an error, because
  Foxy would apply the full-name section whatever the order.
- Foxy: `sites_dir:=`, `tags_file:=` and `use_sim_time:=` lost against the node's section of
  config/localization.yaml; the launch passes them with `dharma_utils.ros.launch.node_overrides`.

## [0.2.0] - 2026-10-23

### Added

- SE(2) EKF over `map → odom`: drift per metre / radian of odometry, updates on `map → base_link`
  with a chi-square gate that grows with the uncertainty, Joseph-form covariance.
- Continuous correction from every known tag in view (`tag.auto_correct`), tag noise from
  distance and view angle with the lever arm of a heading error.
- Optional scan-to-map source (`scan_match.enabled`, `dharma_utils.grid.ScanMatcher`).
- Gravity-aligned `odom`: roll and pitch of the base at the odometry start removed with the IMU
  (`leveling.*`), leveled again after `odometry/restarted`.
- `localization/status` as `LocalizationStatus` (NONE / LOCALIZED / UNCERTAIN, sigmas) and
  `localization/pose` as `PoseWithCovarianceStamped`.
- Shared tooling (ruff, pre-commit, CI with annotations), `test/unit`, `test/ros`, style test.

### Changed

- Node on `DharmaNode`: typed parameters (`estimator.*`, `tag.*`, `scan_match.*`,
  `leveling.*`), frames and base height from `robot.*`; algorithms in pure `core/`.
- `record_tags` is a session driven by the node's timers (no sleep in callbacks); the service
  waits in its own callback group, TF keeps flowing.
- Corrections are stamped as the old `map → odom` 1 ms before the new one (no tf2 ramp).
- Launch: `params_file`, `robot_params`, `use_sim_time`, `log_level`; empty arguments never
  override a params file; the node respawns. Defaults in `config/localization.yaml`.
- Depends on `dharma_utils`; `deps.repos` at `main`.

### Fixed

- One tag detection replaced `map → odom` without covariance, ad-hoc 0.5 m / 15° rejection.
- The auto-correct gate compared `map → odom` (rejected good fixes far from the odometry
  origin, accepted rotations that moved the robot metres).
- `record_tags` blocked the `map → odom` timer for 2 s.
- `record_tags` ran while not localized and from the tag that localized the robot (circular).
- A corrupt tags file crashed `record_tags`; reads are tolerant and the service fails instead.
- `~` in the tags file path was not expanded.
- `load_tags` accepted any path; it must resolve inside `sites_dir`.

### Removed

- `std_msgs/String` status, `max_correction_m` / `max_correction_deg`,
  `auto_correct_period_sec`, `map_frame` / `odom_frame` / `base_frame` (now `robot.frames.*`),
  `tags_record_file`, `tf_transformations` and the ament lint tests.

## [0.1.1] - 2026-10-18

### Added

- CI builds and tests on ROS 2 Humble and Jazzy.
- `docs/` with a short overview.

## [0.1.0] - 2026-10-18

### Added

- Split out of Molly (with the Pashupati history it grew from) as part of the Dharma stack.

### Changed

- Packages renamed `molly_*` → `dharma_*`; default paths under `~/dharma` and `~/.dharma`.
