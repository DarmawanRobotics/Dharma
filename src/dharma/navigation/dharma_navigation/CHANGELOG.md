# Changelog

All notable changes to dharma_navigation. Format: [Keep a Changelog](https://keepachangelog.com), versions
follow [SemVer](https://semver.org).

## [Unreleased]

## [0.2.0] - 2026-10-23

### Added

- `core/` packages of pure Python (config, planning, path, controllers, avoidance, shift,
  follower) with unit tests; nodes on `DharmaNode` with typed, validated parameters.
- Controller and avoidance registries, open to entry points `dharma.controllers` and
  `dharma.avoidance`.
- Oriented footprint check along planned paths; radii from the robot profile.
- Follower pause reasons (`operator`, `estop`, `remote`, `localization`, `battery`),
  `navigation/start`, `stop`, `pause`, `resume` (Trigger), start / stop / inspection hooks.
- Speed profile forward pass; TF age handling (`TF_STARTING`, `TF_STALE`, `TF_CLOCK`,
  prediction of slightly old poses); 360° motion guard in every phase.
- MPPI obstacle cost from the safety scan, warm start and seed; PID anti-windup.
- In-process node tests, style test, pre-commit and the shared CI.

### Changed

- The follower publishes `control/nav_cmd_vel`, reads `control/status` and
  `localization/status` (typed messages); frames come from `robot.frames`.
- Avoidance outputs `heading_offset` (rad) and `yaw_rate_bias` (rad/s), applied the same way by
  every controller.
- Progress is searched in a window against the offset line and capped per tick; stop points are
  detected by progress and passed only when reached.
- One braking model (`dharma_utils.safety`) for path shift, speed profile and the guard.
- Routes: CSV through `dharma_utils.io`, yaw in radians, paths inside `sites_dir` only.
- Parameters renamed into sections (`speed.*`, `safety.*`, `path_shift.*`, `costmap.*`, ...).

### Fixed

- Planner radius below the robot's half diagonal; snapped goals never arriving; follower kept
  walking after a failed plan; cancel blocked behind planning; costmap kept after a parameter
  change; robot pose used without an age check; line of sight through diagonal pinches.
- Blind safety scans (0 / NaN sectors) read as free in path shift, planner and avoidance.
- No zero command when stopping or shutting down; start racing the control loop.
- Path shift speed limit ignoring the measured offset; progress jumping to a parallel leg;
  stop points skipped or triggered early while shifted; joining and final approach checked by
  the front cone only; timers running while paused.
- Unchecked numeric parameters (NaN, zero temperature, negative accelerations).
- Stop points closer than 3 cm dropped by route processing; one-point paths accepted;
  inspections of an earlier stop accepted after a restart; route markers keyed on the count.
- Avoidance smoothing slowing down braking; speed regulator integrating |ω| without reset.
- "Paused until relocalized" never resuming.

### Removed

- POI goals, `site/pois`, `MissionStatus`, `navigation/start_nav` and `navigation/pause`
  (SetBool), `path_follower.launch.py`, `obstacle_avoidance.launch.py`, ament lint tests.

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
