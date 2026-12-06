# Changelog

All notable changes to dharma_perception. Format: [Keep a Changelog](https://keepachangelog.com), versions
follow [SemVer](https://semver.org).

## [Unreleased]

Foxy support: ROS 2 Foxy (Ubuntu 20.04, Python 3.8) next to Humble and Jazzy.

### Added

- Several LiDARs from the robot description: `lidar_sector_node` subscribes every LiDAR of
  `robot.sensors.lidars` (sections `robot.sensors.lidar.<name>`) through the adapter of its
  `type`, filters each cloud in its own frame and bins the obstacle points of all usable ones
  once. Each LiDAR has a state (`OK`, `WAITING`, `MISSING`, `LATE`, `CLOCK`, `WRONG_FRAME`,
  `NO_TF`, `BLIND`, `MALFORMED`, `UNAVAILABLE`), logged on change. Fail closed: a required
  LiDAR that is not `OK` blocks every sector with a reason naming it; an optional one is left
  out. `frame_policy` checks or overrides the header frame, `stamp` takes the header (new
  `input.max_age_sec`, default 0.5 s: older is `LATE`, more than 0.1 s ahead is `CLOCK`) or the
  arrival time, `lowest_beam_deg` sets each cloud's near-field view. The scans carry the oldest
  stamp merged. While `robot.sensors.lidars` is empty, `input.*` still describes one LiDAR as
  before, with a deprecation warning; `input.type: ""` as well blocks every sector and names
  `robot.sensors.lidars`. The 1 s rewind tolerance of the obstacle memories follows the
  LiDARs configured, not the sets of one merge: when an optional LiDAR with newer stamps is
  left out, the older cloud of the other one alone no longer clears the memories. Each
  LiDAR's state is published every second on `diagnostics` as `perception: lidar <name>`: OK,
  ERROR for a required LiDAR that is not `OK`, WARN for an optional one. One more status,
  `perception: lidar scans`, is ERROR while every sector is BLOCKED (and before the first
  scan), so the health monitor sees blocked scans also when only optional LiDARs or none are
  described. A sector that no
  usable LiDAR covers is BLOCKED instead of free, so a LiDAR that is left out no longer frees
  the side only it sees: while a configured LiDAR is left out, each merged cloud covers the
  sectors it had returns in (points off the robot body, the floor included), and every other
  sector is BLOCKED. A frame that carries a field of view (the `laserscan` adapter's frames)
  covers only that azimuth interval, always. With every configured LiDAR merged, and with one
  LiDAR, a sector without returns is free as before.
- `laserscan` input adapter (`input.type: laserscan`, on `input.pointcloud_topic`): a 2D
  `sensor_msgs/LaserScan` becomes points in its scan plane, so a robot with a 2D safety scanner
  gets front and safety scans. `-inf` (REP 117: too close to measure) and ranges below
  `range_min` become a point at `range_min`, so an object against the scanner is not free;
  `+inf` and ranges beyond `range_max` give no point and read free; NaN (REP 117: invalid) and a
  range of exactly 0 (no return, for several 2D drivers) give no point, and a sector whose every
  ray is NaN or 0 is BLOCKED, not free; a scan with no valid range is blind and
  every sector is BLOCKED. The scan reports its field of view (first to last ray, half an
  increment wider on each side), so the sectors a 270° scanner does not see are BLOCKED, not
  free. A scan plane outside `filter.height_min..height_max` above the floor, or one with fewer
  than `blind.min_points` points left in the band, is blind and blocks every sector instead of
  reading free.
- `aruco_detector_node` detects the AprilTag families `tag16h5`, `tag25h9`, `tag36h10` and
  `tag36h11` (OpenCV's AprilTag dictionaries) next to the ArUco ones, with the camera -> tag
  transform apriltag_ros gives (x right, y up, z out of the printed tag), proven on the
  reference bitmap of tag 0 of `tag36h11`. Corners are refined (AprilTag edge fitting for
  these families, sub-pixel corners for ArUco), so a 15 cm tag at 1 m is placed to a few mm.
- `aruco_detector_node` takes its markers from `site/tags` (`dharma_interfaces/SiteTags`, latched):
  every tag of the active site with an id, an ArUco family (`aruco_4x4_50` ... `aruco_7x7_1000`,
  `aruco_original`, `aruco_mip_36h12`) and a size becomes a marker, and each message replaces
  the table, so a site switch needs no restart. Incomplete, unsupported or duplicate tags are
  skipped with a warning; until the first message nothing is detected and one warning says so.
- `console.py` (entry point `dharma.console`): the nodes as launched and their configurations
  for the Dharma console's menuconfig (dharma_console).
- Depth camera obstacles (`depth.*`, off by default): a depth camera's PointCloud2 (e.g. the
  RealSense `depth/color/points`) joins both scans and the memory, for the low objects near the
  robot below a high LiDAR's lowest beam. Same self filter, leveling and height band as the
  LiDAR, plus `range_max`, a floor fitted in every cloud (a few degrees of mount or body pitch
  never lift the far floor into the band; the fit is logged as the mount's offset from its TF),
  `cell_points` per `cell_size` cell against speckles and `confirm_radius` against one-frame
  ghosts. Its own memory (`memory_sec`, odom frame) keeps camera obstacles in the safety scan
  while they are out of the camera's view and below the LiDAR (a box beside the robot as it
  passes); the camera forgets what it sees free again. A silent (`timeout_sec`), blind
  (`min_points`) or unusable camera leaves the scans to the LiDAR alone, or BLOCKS them with
  `required`. RViz: `perception/obstacles` namespace `depth`.
- `ObstacleMemory.forget`: drop the cells a sensor sees now.
- `aruco_detector_node`: ArUco markers (OpenCV, `dictionary`, `ids`, `frames`, `sizes`) on the
  throttled camera as TF frames in the apriltag_ros tag convention, so docking and localization
  take either detector; launch argument `fiducials_detector` (`apriltag` | `aruco`); exec
  dependency `python3-opencv`.

### Changed

- **Breaking:** the launch argument `fiducials` defaults to `false`: `perception.launch.py`
  alone starts `lidar_sector_node` only, without the camera throttle and a tag detector that
  need a camera and fiducials not every robot has. Pass `fiducials:=true` where tags are used.
  The robot_bringup `robot.launch.py` composition sets the argument itself, and the hub's tmux
  robot layout (`scripts/tmux/robot.yaml`) passes `fiducials:=true` since hub pull request #19.
- The sector pipeline filters each cloud, then merges: `core/stage.py` (self filter, blindness,
  leveling, height band of one cloud) and `core/fusion.py` (the obstacle points of several sets
  in the newest set's base frame, older ones moved through odom; one memory timeline), with
  `SectorPipeline.filter` and `SectorPipeline.merge` next to `process`. The memory keeps a point
  while it is below the lowest beam of every sensor (`ObstacleMemory.hidden` takes several
  views). One LiDAR gives the same scans as before, held by a golden test: with one cloud per
  merge, any stamp older than the previous one still clears the obstacle memories. A merge of
  several sets keeps the memories for a newest stamp up to 1 s older than the previous one
  (interleaved sensors); a stamp further back clears them. Several sets block every sector,
  with a reason, when one has no odom pose (its points cannot be moved to the newest pose) or
  is older than `input.timeout_sec` relative to the newest.
- Input adapters behind a registry (`dharma_perception.inputs`, entry point group
  `dharma_perception.inputs`): `pointcloud2` and `livox_custom` are built in, and a package adds
  another without a fork. `input.type` names the adapter (`livox` stays the name of
  `livox_custom`); an unknown name stops the node at start and lists the installed ones instead
  of failing the `choices` check. The Livox byte parser and its tag-noise filter moved from
  `core/livox.py` into the `livox_custom` adapter, so the pure core imports no vendor module and
  `Frame` has no `tags` field. Scans are unchanged.
- The launch argument `fiducials_detector` defaults to `aruco`: the stack's detector, which
  follows `site/tags`, runs instead of `apriltag_ros`, which no manifest installs.
  `fiducials_detector:=apriltag` keeps the old path.
- **Breaking:** `aruco_detector_node` parameters `dictionary`, `ids`, `frames` and `sizes` are
  removed; declare the markers in the site's `tags.json` instead (one edit per site).
- Tidy-up: one-line docstrings (details in this README, the Livox CDR layout as a comment), one
  helper for the respawning nodes of the launch file. No change in behaviour.
- `ThrottleConfig` moved to `core/config.py` (importable without ROS).
- `from __future__ import annotations` in every module; ruff targets Python 3.8.
- Launch uses `dharma_utils.ros.launch.node`: `--log-level` on every distro, respawn where supported.
- Tests use `dharma_utils.ros.compat.init` / `try_shutdown` and `dharma_utils.math.default_rng`.
- No `zip(strict=)`; the Livox parser ignores numpy's NaN comparison warning (numpy < 1.15).
- CI: Foxy in the build and test matrix.
- Launch reads its booleans and assembles the parameters with `dharma_utils.ros.launch`
  (`boolean`, `sim_time`, `parameter_files`, `parameters`). Two behaviour changes come with it: a
  word that is not a boolean in `fiducials`, `draw_tags` or `use_sim_time` raises (before,
  `use_sim_time:=yes` or a typo was silently false), while `yes` / `on` / `no` / `off` / `1` / `0`
  now work like `true` / `false`; a set `params_file` or `robot_params` that does not exist raises
  (as before), and a leading `~` in it is now expanded.

### Fixed

- `pointcloud2` input drops all-zero points, as the Livox parser does: organised clouds (one row
  per beam) fill a missing return with 0, 0, 0, which was read as an obstacle at the LiDAR's
  mount and could hold a sector at the mount's distance when the mount lies outside the
  footprint.
- `front.fov_deg` between 180 and 360 deg: points beyond +-90 deg were dropped by the sector
  binning (wrap-around); every fov up to 360 deg now bins counter-clockwise from `angle_min`.
- Foxy: `use_sim_time:=` lost against a node's section of a params file; the launch passes it with
  `dharma_utils.ros.launch.node_overrides` (also under each node's name).

## [0.2.0] - 2026-10-23

### Added

- Leveling: points rotated by roll/pitch of the base in odom (TF) before the height band.
- Height band relative to the floor from `robot.base_height`; optional ground segmentation.
- k-th nearest point per sector (`front.k`, `safety.k`), sector counts configurable.
- Obstacle memory in the odom frame for the near-field blind zone, merged into the safety scan.
- Livox tag-bit noise filter (adhesion, particles, other; configurable confidence).
- Blindness per azimuth region; watchdog publishing BLOCKED scans when no usable cloud arrives.
- Typed, validated parameters (`input.*`, `front.*`, `safety.*`, `filter.*`, `memory.*`,
  `blind.*`) and the shared `robot.*` profile.
- Launch arguments `robot_params`, `use_sim_time`, `log_level`, `fiducials`, camera topics.
- Unit tests for core, node tests with raw Livox bytes, style test, shared tooling and CI.

### Changed

- Package split into `core/` (pure), `utils/` and thin `DharmaNode` nodes.
- Self filter from the robot footprint (`filter.self_margin`), frames from `robot.frames`.
- Missing sensor TF, missing leveling TF and processing errors publish BLOCKED scans.
- Livox parser validates every length, reads big endian too, returns tags.
- Nodes respawn in launch; empty launch arguments never override parameter files.
- Depends on dharma_utils; deps.repos at main.

### Fixed

- Floor in the band 1.4-2.9 m ahead when the body pitches 2 deg (P1).
- Low objects near the robot dropping out of the safety scan (B4).
- A malformed cloud killing the node (#4).
- Livox noise points blocking sectors (#12).
- Livox path without a real test (#16).

### Removed

- `visitor_tracker_node`, visitor clustering, camera people fusion and their parameters.
- Footprint box parameters (`self_filter_*`), corridor marker parameters, `num_sectors` field.
- ament_flake8 / pep257 / copyright tests, `livox_ros_driver2` and `tf_transformations`
  dependencies.

## [0.1.1] - 2026-10-18

### Added

- CI builds and tests on ROS 2 Humble and Jazzy.
- `docs/` with a short overview.

## [0.1.0] - 2026-10-18

### Added

- Split out of Molly (with the Pashupati history it grew from) as part of the Dharma stack.

### Changed

- Packages renamed `molly_*` → `dharma_*`; default paths under `~/dharma` and `~/.dharma`.
