<div align="center">

# dharma_perception

**What the robot sees around it: LiDAR obstacle sectors for avoidance, a fail-safe 360° safety
scan for the protective field, and the camera throttled for the fiducial detector.**

[![CI](https://github.com/DarmawanRobotics/dharma_perception/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_perception/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Nodes](#nodes) · [Pipeline](#pipeline) · [Depth camera](#depth-camera) · [Limits](#limits) · [Parameters](#parameters) · [Launch](#launch) · [Build](#build)

</div>

---

## Nodes

| Node                                        | Subscribes                                                                                                                                                                                                      | Publishes                                                                                                                                                                                    |
| ------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `lidar_sector_node`                         | the `topic` of every LiDAR in `robot.sensors` ([Several LiDARs](#several-lidars)), else `livox/lidar` or `input.pointcloud_topic` (PointCloud2, or LaserScan with `laserscan`); TF sensor -> base, odom -> base | `perception/sector_scan` (front, avoidance), `perception/safety_scan` (360°, protective field), `perception/obstacles` (markers), `diagnostics` (one status per LiDAR and one for the scans) |
| `apriltag_throttle` (`image_throttle_node`) | `in/image`, `in/camera_info`                                                                                                                                                                                    | `out/image` at `rate_hz`, every `out/camera_info`                                                                                                                                            |
| `apriltag` (`apriltag_ros`)                 | the throttled camera (`fiducials_detector:=apriltag`)                                                                                                                                                           | tag TF frames for dharma_localization                                                                                                                                                        |
| `aruco_detector_node`                       | the throttled camera (default `fiducials_detector:=aruco`), `site/tags`                                                                                                                                         | the markers declared on `site/tags` as TF frames under the camera frame, same tag convention as apriltag_ros (docking, localization)                                                         |

With `depth.enabled`, `lidar_sector_node` also subscribes a depth camera's PointCloud2
(`depth.topic`, see [Depth camera](#depth-camera)). Both scans are
`dharma_interfaces/SectorScan` in `robot.frames.base`, stamped with the cloud time.
`ranges[i] >= range_max` is free; `ranges[i] <= SectorScan.BLOCKED` (0) means blocked or
unknown and consumers treat it as an obstacle at the robot. **Every sector is BLOCKED** when:

- a required LiDAR of `robot.sensors` is not usable, or no LiDAR is usable, or none is described
  ([Several LiDARs](#several-lidars));
- the LiDAR is blind: fewer than `blind.min_points` points off the robot body, or (with
  `blind.min_region_points`) a quarter of the view is empty;
- the sensor mount TF (`robot.frames.base <- sensor`) or, with `filter.level_source: tf`, the
  roll/pitch of the base (`robot.frames.odom -> robot.frames.base`) is missing;
- processing raised an exception, or no usable cloud arrived for `input.timeout_sec`
  (driver down, `livox_ros_driver2` missing, only malformed messages);
- with `depth.required`, no usable depth cloud (see [Depth camera](#depth-camera)).

A malformed message (truncated CDR, wrong encapsulation, bad PointCloud2 layout) is dropped
with a throttled error; the node keeps running, and launch sets `respawn: true` anyway (Humble
and Jazzy; Foxy's launch cannot respawn, a crashed node stays down).

## Several LiDARs

`lidar_sector_node` reads the LiDARs of the robot description (`robot.sensors.lidars` and one
section `robot.sensors.lidar.<name>` each, in the product's `config/robot.yaml`; fields in
dharma_utils `robot/sensors.py`): one subscription per LiDAR through the adapter named by its
`type`, each cloud filtered in its own frame, then the obstacle points of every usable LiDAR
binned once. Each LiDAR has a state, logged when it changes:

| State         | When                                                                                           |
| ------------- | ---------------------------------------------------------------------------------------------- |
| `OK`          | the newest cloud gave obstacle points                                                          |
| `WAITING`     | no cloud yet                                                                                   |
| `MISSING`     | no message for `input.timeout_sec`                                                             |
| `LATE`        | `stamp: header` and the stamp is older than `input.max_age_sec`                                |
| `CLOCK`       | `stamp: header` and the stamp is more than 0.1 s ahead of the node clock                       |
| `WRONG_FRAME` | `frame_policy: check` and the header names another frame than `frame`                          |
| `NO_TF`       | no TF `robot.frames.base <- frame`, or no roll/pitch of the base for `filter.level_source: tf` |
| `BLIND`       | too few points ([blindness](#nodes)), or a 2D scan plane outside the height band               |
| `MALFORMED`   | the message gives no cloud                                                                     |
| `UNAVAILABLE` | the adapter's message package is not installed                                                 |

Fail closed: a `required: true` LiDAR (the default) in any state but `OK` publishes every sector
BLOCKED, the reason naming the LiDAR and its state, so one dead LiDAR of several stops AUTO. A
`required: false` LiDAR that is not `OK` is left out with a throttled warning; it adds points
and never blocks every sector, except when no LiDAR at all is usable. A sector that no usable
LiDAR covers is BLOCKED, not free, so the side of a `required: false` LiDAR that is left out
reads BLOCKED unless another LiDAR sees it. While a configured LiDAR is left out, each merged
cloud covers the sectors it had returns in (any point off the robot body, the floor included);
a frame that carries a field of view (an azimuth interval in the sensor frame, turned into the
base frame by the mount rotation; the mount offset is ignored) covers only that interval, always.
With every configured LiDAR merged, and with one LiDAR, a sector without returns is free.
`frame_policy: override` takes `frame`
whatever the header says (several units sharing one `frame_id`); `stamp: arrival` stamps each
cloud with the node clock (a sensor clock that is not synchronised). An empty header frame
means `frame`. Each cloud's near-field view uses its own `lowest_beam_deg`. The scans carry the
oldest stamp among the clouds merged, so the consumer's age check bounds the oldest data.

Every second the node publishes one `diagnostic_msgs/DiagnosticStatus` per LiDAR on
`diagnostics`, named `perception: lidar <name>` (`perception: lidar input` for the `input.*`
fallback), with the topic as `hardware_id`: OK when the LiDAR is `OK`, ERROR when a required one
is not, WARN when an optional one is not. The message is the state and why; the values are
`state`, `topic`, `frame`, `type` and `required`. One more status, `perception: lidar scans`,
reports the newest scans: ERROR while every sector is BLOCKED (and before the first scan), the
message naming why, whatever the LiDARs are, so it also reaches ERROR when only
`required: false` LiDARs are described and all are down, or when no LiDAR is described; else
OK. Its values are `blocked_sectors` and `sectors` (the front scan, plus the safety scan when
it is enabled).

While `robot.sensors.lidars` is empty the node falls back to one LiDAR from the old `input.*`
parameters, with a deprecation warning and as before (header frame, else `input.frame`; stamps
not checked; `memory.lower_fov_deg`). With `input.type: ""` too, no LiDAR is described: every
sector is BLOCKED and the reason names `robot.sensors.lidars`.

## Pipeline

1. **Parse.** The input adapter named by `input.type` turns each message into points in the
   sensor frame (`dharma_perception/inputs/`, registry `INPUTS`). `livox_custom` (old name
   `livox`): the serialized CustomMsg is read with numpy (~1 ms per Mid-360 scan, no per-point
   Python objects, `livox_ros_driver2` only needed to subscribe). Every length is validated.
   `pointcloud2`: `dharma_utils.ros.pointcloud.read_xyz`, without all-zero points (the missing
   returns of an organised cloud). `laserscan`: a 2D `sensor_msgs/LaserScan`, each range up to
   its `range_max` a point in the scan plane (z = 0 in the scan frame). `-inf` (REP 117: too
   close to measure) and other ranges below `range_min` are a point at `range_min`, so an
   object against the scanner is not free (the self filter still drops that point when it lies
   on the footprint). `+inf` and ranges beyond `range_max` give no point and read free. NaN
   (REP 117: an invalid measurement) and a range of exactly 0 (no return, as several 2D drivers
   report it) give no point either, and a sector whose every ray is NaN or 0 is BLOCKED, not free
   (a cover, dirt or glare on the window); a single invalid ray among valid ones blocks nothing.
   A driver that reports free space as 0 must report `+inf` instead. A scan with no
   valid range is blind and blocks. The scan covers its rays from the first to the last angle
   (half an increment wider on each side): the sectors outside, such as the 90° behind a 270°
   scanner, are BLOCKED ([Several LiDARs](#several-lidars)). Mount a 2D scanner so its plane
   lies inside `filter.height_min..height_max` above the floor (TF mount z plus
   `robot.base_height`, after leveling): a plane outside the band, or fewer than
   `blind.min_points` of its points left in the band (a pitch that tips the plane into the
   floor), is blind and blocks, the reason naming the band. A package adds an adapter without a fork: an `InputAdapter`
   subclass as an entry point in the group `dharma_perception.inputs`.
   An unknown `input.type` stops the node at start with the installed names; an adapter whose
   message package is missing logs an error and the scans stay BLOCKED.
2. **Livox noise** (in the `livox_custom` adapter). The tag byte marks points per field (bits
   0-1 adhesion between objects, 2-3 rain / fog / dust, 4-5 other; 0 high, 1 medium, 2 low
   confidence). Points at `filter.noise_level` (default: low) in the enabled fields are dropped.
3. **Self filter.** Points inside `robot.footprint` grown by `filter.self_margin`.
4. **Level.** Points in base_link are rotated by roll and pitch of the base in odom (TF at the
   cloud stamp), so the band is relative to the floor even while the gait pitches the body.
5. **Height band.** `filter.height_min..height_max` above the floor, with base_link
   `robot.base_height` above it. Optional `filter.ground_segmentation` estimates the floor per
   cell (lowest point within `ground_max_step`) for ramps and thresholds.
   Steps 3 to 5 run per cloud (`core/stage.py`); a blind cloud or missing leveling blocks.
6. **Sectors.** The obstacle points of the clouds are merged first (`core/fusion.py`): an older
   set is moved to the newest set's pose through odom. Several sets block when one has no odom
   pose or is older than `input.timeout_sec` relative to the newest. Each sector's range is the
   `k`-th nearest point (`front.k`, `safety.k`, default 2): a single dust return does not stop
   the robot; a sector with fewer than k points is free. A sector that no usable LiDAR
   covers is BLOCKED (`core/coverage.py`): its field of view, or while a configured LiDAR is
   left out, the sectors its cloud had returns in.
7. **Obstacle memory.** Confirmed safety points are kept in the odom frame for
   `memory.memory_sec` and merged into the safety scan while they are hidden below the lowest
   beam of every sensor (`lowest_beam_deg`, or `memory.lower_fov_deg` for the `input.*` LiDAR). An odometry jump clears the memory, and so
   does a cloud stamped older than the previous one (a replay or restart). A merge of several
   sensors' sets keeps it while the newest stamp is at most 1 s older than the previous one.
   This tolerance holds whenever several LiDARs are configured, also for a merge of one set
   while the others are left out, so a LiDAR that drops out does not clear the memory.
8. **Depth camera** (optional, below). Its obstacle points join both scans; a memory of its
   own keeps them beside the robot.

## Depth camera

A LiDAR mounted high and level sees low objects only far away (see [Limits](#limits)). A depth
camera pitched down sees the floor right ahead: `depth.enabled` merges its PointCloud2
(`depth.topic`, in any frame with TF to the base) into both scans. Every cloud is filtered as
it arrives:

1. **Range.** Points farther than `depth.range_max` from the camera are dropped: stereo depth
   error grows with the square of the range (a D435 at 424 × 240: ~1 cm at 1 m, ~7 cm at 3 m).
2. **Self filter, leveling, height band**: as the LiDAR's (`filter.*`).
3. **Floor fit.** The floor is fitted in the cloud (least squares on the points near the
   nominal floor, refined twice) and heights are measured above it, so a few degrees of error in
   the mount's pitch or roll, or the body pitching, never lift the far floor into the band:
   without it, 3° more pitch than the TF says lifts the floor 2 m ahead by 10 cm, a ghost
   obstacle. A fit with too few points, on a line (a wall fills the view), tilted more than
   `depth.floor_max_tilt_deg` or more than `depth.floor_max_offset` off the nominal floor under
   the robot keeps the nominal floor. Every minute the node logs the fit as the camera mount's
   offset from its TF (`pitch_deg`, `roll_deg`): a steady value is a mount to correct.
4. **Cells.** An obstacle needs `depth.cell_points` points in one `depth.cell_size` cell: a
   wrong stereo depth is a single point, a real object stacks its points above the floor.
5. **Confirmation.** And such a cell within `depth.confirm_radius` in the previous cloud too
   (at most 0.5 s before): a wrong depth lasts one frame, an object stays. A new obstacle is in
   the scans one camera frame later.
6. **Memory.** The camera loses a low box beside the robot as it passes (an L1W's D435i at
   about 0.3 m ahead of the body). Its obstacles stay in the odom frame for `depth.memory_sec`
   and join the safety scan while they are outside the camera's view (the azimuths and
   distances its cloud covers) and below the LiDAR's lowest beam; where the camera sees again,
   it forgets them, and a silent camera forgets nothing until they expire. Remembered points
   are 5 cm cell centres (`memory.resolution`), apart from the LiDAR's memory (`memory.*`).

The newest cloud's points join every LiDAR scan while it is younger than `depth.timeout_sec`
(one point makes a sector's range: the filters above did the confirming). A silent camera, a
blind one (fewer than `depth.min_points` points off the robot body: covered, blinded), a missing
camera TF or a malformed cloud leaves the scans to the LiDAR alone, with a throttled warning;
with `depth.required` they are BLOCKED instead. RViz: the `depth` namespace of
`perception/obstacles` shows the camera's own safety sector hits.

For a RealSense D400: `enable_depth`, `pointcloud.enable` with `pointcloud.stream_filter: 0`
(no texture, so the whole depth field and not only the part the color camera sees), a low
`depth_module.depth_profile` with `decimation_filter`, and `clip_distance` a little beyond
`depth.range_max`. `cell_points` follows the density: 4 at 424 × 240 decimated by 2.

## Limits

- **Near-field blind zone.** A Mid-360 sees down to -7°: mounted 0.53 m above the floor it sees
  a 10 cm object only beyond ~3.5 m. The memory keeps objects seen earlier, but an object that
  appears inside the zone (placed there, or the robot turned on next to it) is not seen. Use a
  pitched mount, a [depth camera](#depth-camera) or a near-field sensor (bumper, ToF, 2D
  scanner) where this matters. A depth camera has a blind zone of its own: right in front of
  the robot below its lowest ray, and beside the robot outside its field of view.
- **Negative obstacles** (stairs down, holes, platform edges) are not detected: missing floor is
  not an obstacle here.
- **Motion distortion.** The scan is not deskewed: a Mid-360 frame spans 100 ms, a point is up
  to `v * 0.1` m off (8 cm at 0.8 m/s, ~2° at 0.4 rad/s). Latency budget from first point to
  published scan: frame 100 ms + driver/transport ~5-10 ms + processing ~10-15 ms (20k points, one desktop core; measure on the target); keep
  `robot.limits.reaction_time` above it (0.25 s default) and the protective field margins
  above the distortion.
- **Sector quantization.** The nearest point of a sector stands for the whole sector:
  72 safety sectors are 5° wide (17 cm at 2 m); raise `safety.num_sectors` for finer fields.
- This is a software safety channel. It does not replace a safety-rated scanner or a hardware
  e-stop (see dharma_control).

## Parameters

`lidar_sector_node` declares typed parameters with ranges and descriptions
(`ros2 param describe`); safety values are read-only at runtime and validated at start. The
robot comes from the shared `robot.*` profile (`frames`, `footprint`, `base_height`, `limits`).
Defaults: [config/perception_params.yaml](config/perception_params.yaml).

The Dharma console's menuconfig ([dharma_console](https://github.com/DarmawanRobotics/dharma_console))
lists every node as launched (`console.py`, entry point `dharma.console`), `apriltag` with the
parameters found in the files.

| Parameter                                                                 | Default                                       |                                                                                                                                                  |
| ------------------------------------------------------------------------- | --------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------ |
| `robot.sensors.lidars`, `robot.sensors.lidar.<name>.*`                    | `[]`                                          | the LiDARs ([Several LiDARs](#several-lidars)); empty: the `input.*` fallback                                                                    |
| `input.max_age_sec`                                                       | `0.5`                                         | described LiDAR with `stamp: header`: an older cloud is `LATE`                                                                                   |
| `input.type`                                                              | `livox`                                       | fallback adapter ([Pipeline](#pipeline)): `livox` / `livox_custom` on `input.livox_topic`, others on `input.pointcloud_topic`; `""`: no fallback |
| `input.frame`                                                             | `livox_frame`                                 | sensor frame when the header has none                                                                                                            |
| `input.timeout_sec`                                                       | `0.5`                                         | no usable cloud this long: BLOCKED                                                                                                               |
| `front.num_sectors` / `fov_deg` / `range_max` / `k`                       | `32` / `180` / `8.0` / `2`                    | avoidance scan, centred ahead; `fov_deg: 360` with `num_sectors: 72` for 360 deg avoidance (reversing)                                           |
| `safety.enabled` / `num_sectors` / `range_max` / `k`                      | `true` / `72` / `4.0` / `2`                   | protective field scan                                                                                                                            |
| `filter.level_source`                                                     | `tf`                                          | `tf`: level with odom -> base (missing: BLOCKED); `none`: base assumed level                                                                     |
| `filter.height_min` / `height_max`                                        | `0.10` / `1.60`                               | band above the floor (m)                                                                                                                         |
| `filter.self_margin`                                                      | `0.05`                                        | footprint margin of the self filter (m)                                                                                                          |
| `filter.ground_segmentation`                                              | `false`                                       | per-cell floor height                                                                                                                            |
| `filter.drop_adhesion_noise` / `drop_particle_noise` / `drop_other_noise` | `true` / `true` / `false`                     | Livox tag fields                                                                                                                                 |
| `memory.enabled` / `memory_sec` / `radius`                                | `true` / `10.0` / `5.0`                       | obstacle memory                                                                                                                                  |
| `memory.lower_fov_deg`                                                    | `-7.0`                                        | lowest beam (near-field zone) of the `input.*` fallback; a described LiDAR has `lowest_beam_deg`                                                 |
| `blind.min_points` / `regions` / `min_region_points`                      | `100` / `4` / `0`                             | blindness                                                                                                                                        |
| `depth.enabled` / `topic`                                                 | `false` / `/camera/camera/depth/color/points` | depth camera PointCloud2 merged into both scans                                                                                                  |
| `depth.timeout_sec` / `required`                                          | `0.3` / `false`                               | an older cloud is not merged: the LiDAR alone (`required`: BLOCKED)                                                                              |
| `depth.range_max` / `min_points`                                          | `3.0` / `200`                                 | farther from the camera: dropped; fewer points: the camera is blind                                                                              |
| `depth.cell_size` / `cell_points` / `confirm_radius`                      | `0.05` / `4` / `0.15`                         | an obstacle cell and its confirmation in the previous cloud (0: off)                                                                             |
| `depth.floor_fit` / `floor_max_tilt_deg` / `floor_max_offset`             | `true` / `5.0` / `0.05`                       | heights above the fitted floor; limits of an accepted fit                                                                                        |
| `depth.memory_sec`                                                        | `6.0`                                         | camera obstacles out of its view stay this long (0: off)                                                                                         |
| `publish_markers`                                                         | `true`                                        | `perception/obstacles`                                                                                                                           |

## Fiducial markers

`aruco_detector_node` (OpenCV `cv2.aruco`, 4.2 to 4.7+ APIs) detects the markers the active site
declares. It subscribes to `site/tags` (`dharma_interfaces/SiteTags`, latched, published by
dharma_mapping's `site_manager_node` from the site's `tags.json`): every tag with an `id`, a
`family` and a `size` becomes a marker, and each new message replaces the whole table, so a site
switch needs no restart. Supported families are the AprilTag ones (`tag16h5`, `tag25h9`,
`tag36h10`, `tag36h11`) and the ArUco ones (`aruco_4x4_50` to `aruco_7x7_1000`, `aruco_original`
and `aruco_mip_36h12` where the installed OpenCV has it); one site may mix them. A tag
without id, family or size, of another family, or with an id declared twice is skipped with a
warning that names its frame. Until the first message the node detects nothing and warns once.

On the rectified, throttled camera (mono8, rgb8, bgr8, rgba8, bgra8) it refines the corners
(AprilTag edge fitting for the AprilTag families where OpenCV has it, sub-pixel corners
otherwise), estimates each pose with `solvePnP` (IPPE_SQUARE, edge length `size`) and
broadcasts `<image frame> -> <frame>` at the image stamp. For an AprilTag this is the frame apriltag_ros gives it (`pose_estimation_method:
pnp`): x to the right of the printed tag, y up, z out of it toward the viewer, so maps recorded
with apriltag_ros stay valid. An ArUco marker gets the same turn from OpenCV's marker frame (z
toward the viewer, x to the left of the printed marker, y down). Poses beyond `max_distance` are
dropped.

| Parameter      | Default |                                        |
| -------------- | ------- | -------------------------------------- |
| `max_distance` | `6.0`   | m, poses further than this are dropped |

## Launch

```bash
ros2 launch dharma_perception perception.launch.py robot_params:=robot.yaml
ros2 launch dharma_perception perception.launch.py fiducials:=true params_file:=site.yaml
ros2 topic hz /perception/safety_scan
```

| Argument                       | Default                    |                                                                  |
| ------------------------------ | -------------------------- | ---------------------------------------------------------------- |
| `params_file`                  |                            | parameters on top of the package defaults                        |
| `robot_params`                 |                            | the product's robot profile (`/**: ros__parameters: robot: ...`) |
| `use_sim_time`                 |                            | `true` in simulation (empty: not set)                            |
| `log_level`                    | `info`                     |                                                                  |
| `fiducials`                    | `false`                    | `apriltag_throttle` + the tag detector                           |
| `fiducials_detector`           | `aruco`                    | `aruco` (`aruco_detector_node`) or `apriltag` (`apriltag_ros`)   |
| `camera_image` / `camera_info` | `/camera/camera/color/...` | camera topics                                                    |
| `draw_tags`                    | `false`                    | `apriltag_draw_node` (debug, needs that package)                 |

`fiducials`, `draw_tags` and `use_sim_time` take `true` / `1` / `yes` / `on` or `false` / `0` /
`no` / `off`; any other word stops the launch with an error. A set `params_file` or
`robot_params` that does not exist stops it too.

## Build

Needs [`dharma_utils`](https://github.com/DarmawanRobotics/dharma_utils) and
[`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces) (`deps.repos`);
`livox_ros_driver2` at runtime for the Livox input, and `apriltag_ros` only with
`fiducials_detector:=apriltag`. Runs on ROS 2
Foxy (Python 3.8), Humble and Jazzy; on Foxy (Ubuntu 20.04) install loguru with `pip3 install
loguru`.

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_perception.git
vcs import . < dharma_perception/deps.repos
cd ~/ws && rosdep install --from-paths src --ignore-src -y --skip-keys livox_ros_driver2
colcon build && colcon test && colcon test-result --verbose
```

Tests: `test/unit` (core, no ROS), `test/ros` (in-process node tests and the input adapters; the
Livox path is fed serialized bytes through the node's raw callback `on_input`, so it runs
without `livox_ros_driver2`), `test/test_style.py`. Lint: `pre-commit run --all-files`.

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one repository per part:
[utils](https://github.com/DarmawanRobotics/dharma_utils) ·
[interfaces](https://github.com/DarmawanRobotics/dharma_interfaces) ·
[odometry](https://github.com/DarmawanRobotics/dharma_odometry) ·
[localization](https://github.com/DarmawanRobotics/dharma_localization) ·
**perception** ·
[mapping](https://github.com/DarmawanRobotics/dharma_mapping) ·
[navigation](https://github.com/DarmawanRobotics/dharma_navigation) ·
[health](https://github.com/DarmawanRobotics/dharma_health) ·
[console](https://github.com/DarmawanRobotics/dharma_console) ·
[rviz](https://github.com/DarmawanRobotics/dharma_rviz) ·
[sim](https://github.com/DarmawanRobotics/dharma_sim).

A robot product pins released versions in its `.repos` file (vcstool) and passes its robot and
site values in its own parameter files, on top of the package defaults in `config/`. Releases
follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_perception is released under the [Apache License 2.0](LICENSE).
