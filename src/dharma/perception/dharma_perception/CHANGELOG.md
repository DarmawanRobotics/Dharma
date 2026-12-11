# Changelog

All notable changes to dharma_perception. Format: [Keep a Changelog](https://keepachangelog.com), versions
follow [SemVer](https://semver.org).

## [Unreleased]

### Added

- Static and moving obstacles (`moving.*`, off by default: nothing published, nothing else
  changes). New topic `perception/safety_moving` (`SectorScan`), one with every `safety_scan`
  (published right after it, in the same callback), with its header (stamp, frame),
  `angle_min`, `angle_increment`, `range_max` and number of ranges: per sector what
  `safety_scan` reads without the obstacles known to be static (`safety.k`-th nearest of the
  LiDAR points not static, remembered grid obstacles not static, the depth camera's); BLOCKED
  or NaN sectors copied unchanged, so never nearer than `safety_scan`. On the visibility grid
  (needs `visibility.enabled`) an obstacle is static once in place within `moving.tolerance`
  (0.10 m) for `moving.static_after_sec` (1.5 s), or `moving.settle_sec` (3 s) when it
  appeared where free space was seen within `moving.appear_window_sec` (2 s); a first point
  where free space was just seen starts its surroundings over; nothing settles out of view;
  beyond the grid, without an odom pose and after the grid is cleared everything is moving.
  Consumers read a missing or stale `safety_moving` as everything moving (`safety_scan`).
  About 0.8 ms per 98k-point cloud on a desktop core (owner 2026-12-10: pass what stands
  still, even through a tight gap; be careful around what moves).
- `visibility.body_band` (m, default 0: off): unseen space within that distance of the body
  (the footprint grown by the self-filter bands, the `robot.body` parts grown by
  `filter.body_margin`) is not reported in `perception/safety_unseen`: it reads known free.
  Unseen space beyond it is reported as before, from the band's edge (exact, not the next
  sample) and never nearer than without the band; band returns and remembered obstacles are
  untouched. No LiDAR head of an S10 sees the floor beside its body (the strip |x| < 0.22 m is
  outside both heads' fields, the masks close the low diagonals), so `safety_unseen` started at
  the self-filter band all round and the known-free rule refused every turn in place, in REMOTE
  and AUTO (bag of 2026-12-10). Measured there: ahead and behind the floor is seen again
  0.04-0.14 m off the body, beside it and at the diagonals never; S10 `body_band: 0.12` (its
  replayed turns in place pass the known-free rule from 0.09 m).
- `side_camera.*` (`enabled` false by default, `topic` `/side_camera/obstacles`, `max_age` 0.6 s,
  `max_distance` 0.3 m): lidar_sector_node subscribes the side cameras' obstacle cloud
  (`PointCloud2`, base frame or a frame fixed to it) only when enabled, and merges the points of
  the newest cloud within `max_distance` of the body (off the robot itself) into
  `perception/safety_scan` while it is younger than `max_age`: per sector the nearer range,
  BLOCKED sectors and LiDAR obstacles kept. Older or missing data adds nothing, with a WARN on
  `diagnostics` (`lidar_sector: side camera`). The rule for the band: skip it unless a camera
  sees something there. The merge is the pure `core.side_camera.merge_points()`. New
  dependency: `diagnostic_msgs`.
- `visibility.still_forget_sec` (default 0: off): an unseen obstacle is forgotten that long
  after it was last seen even while the robot stands still. `memory_sec` counts moving time
  only, so a stray or departed obstacle in the unseen slab beside or behind the body held a
  turn in place for ever: the refused turn never moved the robot to age it (S10, 2026-12-10).

- `filter.level_source: imu`: lidar_sector_node levels every cloud with the robot's IMU (the
  sample at the cloud stamp, its orientation, the same checks as the IMU fallback) and takes
  only the pose (x, y, yaw) from odom -> base; without a usable IMU sample within
  `filter.tilt_max_age` odom -> base levels it (logged on change), without both BLOCKED. A
  memory that needs the odom pose keeps the IMU here and BLOCKS a cloud without odom -> base.
  `tf` stays the default and unchanged. On the S10 Pro FAST-LIO's attitude came up 4.2 degrees
  off after a reboot under load (2026-12-10; the IMU within 0.02 degrees of gravity): the floor
  0.54 m ahead rose into the near band and the robot stood in EMERGENCY.
- `filter.floor_height_topic` (off by default): the floor of lidar_sector_node follows a reported
  height of base_link above the floor (`std_msgs/Float32`, e.g. the S10 driver's `height`), for a
  robot that stands at more than one height. Without a fresh height in `floor_height_min`-
  `floor_height_max`: `robot.base_height` again, warned. The `robot.body` boxes stay at
  `base_height`.
- Visibility model of lidar_sector_node (`visibility.*`, off by default: no change for a robot
  that does not enable it). The sensor heads behind the input topic (`visibility.heads`, TF
  frames) share a field of view (elevation, azimuth, `range_min`, the beam origin
  `optical_offset`), optionally a measured transmission mask per head (`visibility.masks`), and
  the parts of `robot.body.boxes` occlude. A static table says which live heads see every
  height of `visibility.heights` in each cell; a head with fewer than
  `visibility.min_head_points` points in the part of its view no other head shares is dead and
  sees nothing (overlapping fields are warned about at table build). New topic
  `perception/safety_unseen` (`SectorScan`, same header, layout and QoS as `safety_scan`, same
  callback): per sector the distance where space stops being known free, i.e. no live head
  sees it now and none did within `visibility.seen_free_sec` (1 s). `range_max`: nothing
  unseen; BLOCKED only when the input is invalid (blocked scans, a head TF missing), to be read
  as all unseen. Returns in the self-filter band (`safety.k` of them in a sector) read unseen at
  their range: possibly in contact (`visibility.band_contact`). The S10 Pro's slab beside the
  body (|x| < 0.267 m), until now free in `safety_scan`, reads unseen from the body edge while
  standing and stays known free while driving past it.
- Visibility-aware obstacle memory (with `visibility.enabled`, instead of `memory.*`): an odom
  grid (`visibility.grid_size`, `resolution`) records when each cell was last observed; an
  obstacle cell keeps its height band and its point nearest the robot while no head sees it, is
  cleared when a live head sees a height inside that band, and decays after
  `visibility.memory_sec` of time while moving (0: no time limit) or `visibility.memory_distance`
  of travel. Kept points join `safety_scan` and `sector_scan`. A BLOCKED cloud keeps the grid;
  no odom pose, an odom jump, an older stamp or a gap longer than `memory_sec` clear it. It needs
  no odom pose, so the IMU still levels the clouds; it needs the known-free rule of the motion
  side (the robot check reports one without the other).
- `visibility_mask` (`ros2 run dharma_perception visibility_mask`): a head's measured
  transmission mask (elevation x azimuth, `.npz`) from clouds recorded while the robot stands
  in open space (rosbag2 or `.npz`): a bin (2° by 2°) is open when it returns off the robot in
  `--min-fraction` (0.2) of the clouds; closed patches smaller than `--min-region` (6 bins) are
  sampling noise and opened. Procedure in the README (Visibility).
- `filter.self_margin_side`, `filter.self_margin_rear` (negative, the default: `self_margin`):
  a self-filter band per edge, so a wide band ahead no longer hides the sides. Points inside a
  part of `robot.body.boxes`, grown by `filter.body_margin` (0.02 m), are the robot too (a
  LiDAR guard masked without a wide band).
- `filter.floor_fit` (false), `floor_fit_radius` (1.5 m), `floor_max_offset` (0.05 m),
  `near_height_min` (0.10 m): heights above a floor plane fitted near the robot, with a lower
  band bottom there (feet near the robot); the nominal floor when no fit is clear, with a
  throttled warning naming why. The band returns of the visibility model use the same fit.

- `perception/cloud_preview`: lidar_sector_node republishes every cloud it reads, thinned to
  `preview.max_points` (4000) points spread evenly over the scan, float32 x, y, z in the sensor
  frame with the cloud's frame and stamp (through float seconds: within a microsecond, the same
  as the scans'), only while something subscribes. dharma_bridge (the app's lidar view) and
  dharma_health (the LiDAR's rate and stamps) take it instead of the whole cloud, so
  lidar_sector_node is the only node that always reads the S10's 2.5 MB clouds at 10 Hz
  (grid_mapper_node still reads them while mapping, localization_node with
  `scan_match.enabled`). A message the node cannot read gives no preview.
- lidar_sector_node levels a cloud with the robot's IMU when odom -> base has no transform
  within `filter.tilt_max_age` of it (odometry late, restarting or missing), instead of blocking
  every sector. The IMU is the robot profile's (`robot.odometry.imu`, else the first of
  `robot.sensors.imus`); the sample stamped nearest the cloud gives the roll and pitch of
  `robot.frames.base` through the URDF's IMU mount, its yaw left out. An IMU without orientation
  (`orientation_covariance[0]` -1, or the message default (0, 0, 0, 1) that livox_ros_driver2's
  `/livox/imu` always sends), not z-up, more than 10 degrees from its accelerometer's gravity
  low-passed over 1 s, or not within `filter.tilt_max_age` of the cloud (another clock) is not
  used, and with neither source the scans stay BLOCKED as before. A cloud leveled by the IMU has
  no odom pose, so `memory.enabled` or a depth camera's `depth.memory_sec` keep the IMU out. The
  IMU is read on a node and thread of its own (`lidar_sector_node_imu`, the EventsExecutor where
  rclpy has it): its 200 Hz never wake the executor of the clouds and TF. New parameter
  `filter.imu_fallback` (true; false: TF only). A change of source is logged with the reason and
  the roll and pitch, at most every 5 s, the current source last. On the S10 Pro (`/s10/imu`, a
  real attitude: roll and pitch within 0.15 degrees of the accelerometer's gravity) the scans
  stay usable while FAST-LIO restarts or falls 0.5 s behind.

- `visibility.hold_sec` and `visibility.clear_sec` (0 by default: cleared on the first free
  observation, as before): an obstacle of the grid memory stays `hold_sec` after it was last
  seen even where a head sees its cell free (a dark object, a missed ring, a skipped cloud), and
  clears only once its cell is seen free for `clear_sec` without a break (seen occupied or
  unseen starts over). A person who walks away clears within about the longer of the two.
  Unseen cells keep `memory_sec` and `memory_distance`.

### Changed

- `core/config.py` split: `DepthConfig` and `PreviewConfig` in `core/config_depth.py`,
  `VisibilityConfig` in `core/config_visibility.py` (still importable from `core/config.py`);
  `Floor` and `fit_floor` in `core/floor.py` (still importable from `core/depth.py`).

- lidar_sector_node keeps up on a slow computer (S10 Pro, RK3588): it takes TF on a thread of its
  own (every scan was BLOCKED, "no roll/pitch of the base", once /tf fell behind the clouds), the
  obstacle memory finds its cells by one int64 key and the nearest and second-nearest range of a
  sector come without a sort: about a quarter less CPU, safety scans 0.2 s old at 10 Hz instead
  of 0.7 s at 7.5 Hz.
- lidar_sector_node reads the LiDAR and the depth cloud with `SENSOR_LATEST` (a queue of one,
  was five): a cloud that takes longer than the scan period is followed by the newest one, never
  by an older one from the queue. On the S10 Pro the queued clouds made safety scans reach the mux
  0.5 to 0.68 s old (its `scan_max_age_sec` is 0.5) and the field went STALE.
- lidar_sector_node gives the same scans, bit for bit, for less CPU per cloud: the PointCloud2
  input reads the points without copying the message (`read_xyz(drop_zero=True)`), the self
  filter runs once per cloud instead of twice, and the safety scan places the obstacle points in
  their sectors once for the k-point confirmation and the ranges (`kth_ranges_located`). On an
  x86 PC (Core Ultra 9 285K) the S10's cloud is read in 1.8 instead of 4.1 ms and a
  98,000-point cloud takes 18 instead of 22 ms in the pipeline (default parameters).

- lidar_sector_node with the visibility model, the floor fit and the body boxes costs about what
  it did without them (S10 Pro, RK3588: 85 % of its core and `safety_scan` at 5.6 to 6.2 Hz
  since they came, 43 to 50 % and 10 Hz before). On an x86 PC the S10's cloud (91k points, S10
  profile) takes 7.7 instead of 20.3 ms in the pipeline (4.4 before the visibility model); the
  scans are the same bit for bit except through the floor fit. The grid takes the obstacle points
  per cell (one radix sort and a reduction per cell, no `np.minimum.at` per point); the unseen
  samples on the robot are left out once, what no live head sees is cached per set of live
  heads, and only those within the grid's reach are looked up in it; the blind check counts its
  quarters by the signs of x and y (no arctan2, no copy of the cloud); the front and safety scans
  share one range and bearing per obstacle point; a cloud already in base_link is not
  transformed; the band offsets above the fitted floor need no gathers.
- The floor fit (`filter.floor_fit`, `depth.floor_fit`) fits every n-th of more than 8192
  candidates, counted as all of them for its 100-point minimum: on the S10's clouds the plane
  moves at most 2 mm within 1.5 m (floor noise 10 mm), and about 20 of 52,000 obstacle points a
  cloud, at the band's bottom, come or go.

- `visibility_mask` opens ring gaps (`--close-gaps-deg`, 2°: ISO 3691-4 test piece B, 70 mm,
  at 2 m; 0: off): closed runs between open bins no longer than that along the elevation (a
  dead or missing channel, a closed line across the azimuths) and, where a bin spans a quarter
  of it or less, along the azimuth (near the head's axis). The lone-bin step did not catch
  lines. On the S10's clouds: 14 and 30 bins of 2° (front, rear), the rear head's axis among
  them, which read unseen 0.6 to 0.9 m behind the robot (170° to 180°); with 1° bins the dead
  Airy channels (73°, 77°, 81°, 85°) read unseen 0.7 to 0.8 m at 0°, ±10° and 180°, now 3 to 4 m.
  The shadows of the guards, the U bars and the hip actuators stay closed.

- The grid memory forgot an obstacle the robot came up to as soon as its cell entered the
  self-filter band (5 to 6 cm on the S10): the table counted a band
  cell as observed while the filter drops what is there, so the obstacle left `safety_scan`
  (trial 2026-12-10 02:04:58: a person in the front band, only `band_contact` capped the speed
  at 0.3 m/s). A cell on the robot or in its band is no observation now and takes no obstacle:
  the obstacle stays until its cell is seen off the band (or `memory_sec`, `memory_distance`),
  and returns in the band (a guard leak, the legs) still never become obstacles.

### Fixed

- `visibility.body_band` skips unseen space beside the body only, never ahead of the nose or
  behind the tail: someone standing right at the nose is inside the front head's minimum range
  and hides the space behind them, and the band read that space known free (an S10 walked into
  a person standing at its nose).

- `side_camera.*`: camera points join `perception/safety_moving` too, not only `safety_scan`. A
  point the moving scan lacked read as a static obstacle, so the protective field passed it at
  the static gaps and without the person allowance.

- lidar_sector_node blocked every sector ("no roll/pitch of the base") for about half a second
  whenever FAST-LIO's pose came a little late, even standing still (S10 Pro, every minute or
  two): the newest odom -> base was aged against the node's clock, which already holds how late
  the cloud is read (0.13 to 0.2 s on the S10: first-point stamp, 0.1 s scan, 2.4 MB through
  DDS). That left the odometry 0.1 to 0.17 s of the S10's `filter.tilt_max_age` 0.3, and none
  to 0.07 s of the default 0.2. It is aged against the cloud stamp now: `filter.tilt_max_age`
  is how far the transform may lie from the cloud. Measured on the S10: a block came with a
  0.3 s gap in FAST-LIO's `camera_init -> body`, its newest pose 0.1 s before the cloud. With
  an obstacle memory on (`memory.enabled`, `depth.memory_sec`) the transform must also be at
  most `filter.tilt_max_age` old by the clock, as before: the memory places the cloud's points
  with its pose.

## [0.4.0] - 2026-12-08

### Changed

- The short `docs/README.md` is removed: it repeated this README, whose header no longer links it.
- BREAKING CHANGE: the input defaults name no sensor. `input.type`, `input.livox_topic`,
  `input.pointcloud_topic` and `input.frame` were `livox`, `livox/lidar`,
  `/cloud_registered_body` and `livox_frame` in the code and in `config/perception_params.yaml`;
  they are empty now, because one robot's LiDAR is not a default for every robot. Without
  `input.type`, or without the topic its adapter reads, `lidar_sector_node` refuses to start
  with a named error: `input.type is not set`, `input.livox_topic is not set` or
  `input.pointcloud_topic is not set`. A cloud whose header has no frame while `input.frame` is
  empty blocks every sector (`no sensor frame`) instead of assuming `livox_frame`. Migration:
  under dharma_bringup nothing changes, it sets these values from the robot file's LiDAR. A
  launch without dharma_bringup sets them in its parameter file; the old behaviour is
  `input.type: livox_custom`, `input.livox_topic: livox/lidar`, `input.frame: livox_frame`.
  Known break: dharma_console checks a pending `lidar_sector_node` edit against the values in
  the product's files only, and a dharma_bringup product has no `input.*` there (bringup sets
  them at launch). Until dharma_console merges the bringup-derived values before that check,
  every such edit reports `lidar_sector_node: input.type is not set`. Follow-up: dharma_console.
- BREAKING CHANGE: the defaults declare no site tags. The `apriltag` (apriltag_ros) section of
  `config/perception_params.yaml` no longer sets `tag.ids: [2, 4]`,
  `tag.frames: [base_map, charging_dock]` and `tag.sizes`: those were one site's tags, and a
  mismatch with another site's `tags.json` was a silent "no tag". A site's tags live in its
  `tags.json` only; the default detector, `aruco_detector_node`, reads them from `site/tags`.
  Migration: with the default `fiducials_detector:=aruco` nothing changes. A product that still
  runs `fiducials_detector:=apriltag` sets `tag.ids`, `tag.frames` and `tag.sizes` of the
  `apriltag` node in its own parameter file, equal to its site's `tags.json`; without them
  apriltag_ros publishes no site frames.

## [0.3.0] - 2026-12-07

Foxy support: ROS 2 Foxy (Ubuntu 20.04, Python 3.8) next to Humble and Jazzy.

### Added

- `laserscan` input adapter (`input.type: laserscan`, on `input.pointcloud_topic`): a 2D
  `sensor_msgs/LaserScan` becomes points in its scan plane, so a robot whose LiDAR is a 2D
  scanner gets front and safety scans. `-inf` (REP 117: too close to measure) and ranges below
  `range_min` become a point at `range_min`, so an object against the scanner is not free;
  `+inf`, NaN, a range of exactly 0 (no return, for several 2D drivers) and ranges beyond
  `range_max` give no point. NaN, 0 and a finite range above `range_max` (an error code of
  several drivers, discarded by the LaserScan definition) are no evidence; `+inf` is free, so
  a scan that sees nothing within range (open space) is free, not blind. Free space
  reaches no farther than the scan's own `range_max`: a sector without an obstacle reads at most
  that range, not `front.range_max` or `safety.range_max`, measured from the sensor's mount (a
  scanner 0.4 m ahead of `base_link` reads 0.4 m less behind the robot; a tilted plane only as
  far as it reaches level). The header of every scan is checked in one place: a scan whose
  `range_min` or `range_max` is not finite or breaks `0 <= range_min < range_max`, whose
  `angle_min`, `angle_max` or `angle_increment` is not finite, whose `angle_increment` is 0,
  whose `angle_max` lies more than one increment away from the last ray's azimuth, or whose
  rays span more than a full turn blocks every sector at once, with a throttled error
  `input blind, scans BLOCKED` naming the field. Before, a NaN `range_max` read free out to
  `safety.range_max`, a NaN angle read every sector free, and a negative `range_min` or an
  `angle_max` that does not fit the rays was not checked at all. A scan without rays (an empty
  `ranges[]`) is blind whatever `blind.min_points` says. A ray is evidence only for the sector
  its own direction falls in (seen from the sensor's mount) and is never widened: a sector that
  no ray with evidence falls in is unmeasured and BLOCKED. Before, each ray covered half an
  increment on either side, so two, three or four `+inf` rays spread over a turn read the whole
  circle free, and rays a little closer than a sector missed a sector behind an off-centre
  mount. The sectors partly outside the rays' field (first to last ray), seen from the sensor's
  mount position and rotation from the robot body out to the sector's `range_max` (behind a
  270° scanner, beside the robot behind a scanner at the front edge), and the sectors whose
  rays all lack evidence (NaN or 0, tipped out of the band by a pitched body, or hitting the
  robot body, which hides what lies behind it) are BLOCKED, not free. A driver whose scan
  wraps past one full turn must be cropped to one turn: the header check refuses it. A scan
  plane outside `filter.height_min..height_max` above the floor, or one where fewer than
  `blind.min_points` rays give evidence in the band (a point in it, or free space along a line
  that stays in it out to `safety.range_max`), is blind and blocks every sector with a reason
  naming the band. A 2D scan gives one point per ray, so `k` 2 would lose a thin obstacle one
  ray hits: with `input.type: laserscan` the node refuses to start unless `front.k` and
  `safety.k` are 1. A scanner that does not see all around publishes BLOCKED safety sectors
  on every scan. The decided behaviour is that AUTO stops only when BLOCKED or blind sectors
  lie in the direction of motion, so a front-only 2D scanner drives forward; dharma_navigation
  implements it. Until that change is merged there, its follower and planner take any BLOCKED
  safety sector for a blind scan and such a robot holds AUTO. The README
  states that the node takes exactly one LiDAR input and that merging several LiDARs is the
  robot's job.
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

- The perception nodes run under a namespace: `config/perception_params.yaml` keys its node
  sections `/**/<node>` (`/**/lidar_sector_node`, `/**/apriltag_throttle`, `/**/apriltag`,
  `/**/aruco_detector_node`), and `perception.launch.py` passes the namespace `PushRosNamespace`
  set to `dharma_utils.ros.launch.parameters`, so a node launched as `/<namespace>/<node>`
  reads the defaults on Foxy, Humble and Jazzy (on Foxy through a copy of each file for that
  node). Before, a node in a namespace got none of them. The defaults start with an empty
  `/**` section, so a `/**/<node>` entry of any file wins over a `/**` entry (the robot
  profile's `robot.*`) whatever the file order; before, a `robot.*` key under a node section of
  `robot_params` lost to the same key under `/**` in `params_file`. Launched at the root, the
  nodes get the same values as before. Tools that read the defaults by section name must use
  the `/**/<node>` keys. The order is fixed whatever the file order: `/**`, then `/**/<node>`,
  then the node's full name (`/lidar_sector_node`, `/robot1/lidar_sector_node`; the bare name
  at the root), a later section winning and, for one section, the later file. An override
  belongs under the full name: a `/**/<node>` key in `params_file` loses to the same key under
  the bare or full name in `robot_params`, and a `/**` key never changes a default. The launch
  warns about every key of `robot_params` or `params_file` that an earlier file beats this way.
  Needs `dharma_utils` #21 and #28 (`node_namespace`, `parameters(namespace=)` and the Foxy
  copies).
- **Breaking:** the launch argument `fiducials` defaults to `false`: `perception.launch.py`
  alone starts `lidar_sector_node` only, without the camera throttle and a tag detector that
  need a camera and fiducials not every robot has. Pass `fiducials:=true` where tags are used.
  The robot_bringup `robot.launch.py` composition sets the argument itself, and the hub's tmux
  robot layout (`scripts/tmux/robot.yaml`) passes `fiducials:=true` since hub pull request #19.
- The sector pipeline takes one LiDAR cloud per scan (one LiDAR input, owner decision of
  2026-12-06: merging several LiDARs into one cloud is the robot's job). The per-cloud stage
  (self filter, blindness, leveling, height band) is `core/stage.py`, with
  `SectorPipeline.filter` next to `process`, and the memories' clock is `core/timeline.py`. The
  several-cloud merge of the unreleased stage split (`core/fusion.py`, `SectorPipeline.merge`, a
  list of views in `ObstacleMemory.hidden`) is removed again before any release: nothing called
  it. One LiDAR gives the same scans as before, held by a golden test, and any cloud stamped
  older than the previous one still clears the obstacle memories.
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
