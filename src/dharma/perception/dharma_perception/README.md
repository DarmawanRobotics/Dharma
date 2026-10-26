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

[Nodes](#nodes) · [Pipeline](#pipeline) · [Limits](#limits) · [Parameters](#parameters) · [Launch](#launch) · [Build](#build)

</div>

---

## Nodes

| Node                                        | Subscribes                                                                                                                     | Publishes                                                                                                                        |
| ------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------ | -------------------------------------------------------------------------------------------------------------------------------- |
| `lidar_sector_node`                         | `livox/lidar` (Livox CustomMsg, raw bytes, default) or `input.pointcloud_topic` (PointCloud2); TF sensor -> base, odom -> base | `perception/sector_scan` (front, avoidance), `perception/safety_scan` (360°, protective field), `perception/obstacles` (markers) |
| `apriltag_throttle` (`image_throttle_node`) | `in/image`, `in/camera_info`                                                                                                   | `out/image` at `rate_hz`, every `out/camera_info`                                                                                |
| `apriltag` (`apriltag_ros`)                 | the throttled camera                                                                                                           | tag TF frames for dharma_localization                                                                                            |
| `aruco_detector_node`                       | the throttled camera (`fiducials_detector:=aruco`)                                                                             | ArUco markers `ids` as TF frames `frames` under the camera frame, same tag convention as apriltag_ros (docking, localization)    |

Both scans are `dharma_interfaces/SectorScan` in `robot.frames.base`, stamped with the cloud
time. `ranges[i] >= range_max` is free; `ranges[i] <= SectorScan.BLOCKED` (0) means blocked or
unknown and consumers treat it as an obstacle at the robot. **Every sector is BLOCKED** when:

- the LiDAR is blind: fewer than `blind.min_points` points off the robot body, or (with
  `blind.min_region_points`) a quarter of the view is empty;
- the sensor mount TF (`robot.frames.base <- sensor`) or, with `filter.level_source: tf`, the
  roll/pitch of the base (`robot.frames.odom -> robot.frames.base`) is missing;
- processing raised an exception, or no usable cloud arrived for `input.timeout_sec`
  (driver down, `livox_ros_driver2` missing, only malformed messages).

A malformed message (truncated CDR, wrong encapsulation, bad PointCloud2 layout) is dropped
with a throttled error; the node keeps running, and launch sets `respawn: true` anyway (Humble
and Jazzy; Foxy's launch cannot respawn, a crashed node stays down).

## Pipeline

1. **Parse.** Livox: the serialized CustomMsg is read with numpy (~1 ms per Mid-360 scan, no
   per-point Python objects, `livox_ros_driver2` only needed to subscribe). Every length is
   validated. PointCloud2: `dharma_utils.ros.pointcloud.read_xyz`.
2. **Livox noise.** The tag byte marks points per field (bits 0-1 adhesion between objects, 2-3
   rain / fog / dust, 4-5 other; 0 high, 1 medium, 2 low confidence). Points at
   `filter.noise_level` (default: low) in the enabled fields are dropped.
3. **Self filter.** Points inside `robot.footprint` grown by `filter.self_margin`.
4. **Level.** Points in base_link are rotated by roll and pitch of the base in odom (TF at the
   cloud stamp), so the band is relative to the floor even while the gait pitches the body.
5. **Height band.** `filter.height_min..height_max` above the floor, with base_link
   `robot.base_height` above it. Optional `filter.ground_segmentation` estimates the floor per
   cell (lowest point within `ground_max_step`) for ramps and thresholds.
6. **Sectors.** Each sector's range is the `k`-th nearest point (`front.k`, `safety.k`, default
   2): a single dust return does not stop the robot; a sector with fewer than k points is free.
7. **Obstacle memory.** Confirmed safety points are kept in the odom frame for
   `memory.memory_sec` and merged into the safety scan while they are hidden below the lowest
   beam (`memory.lower_fov_deg`). An odometry jump clears the memory.

## Limits

- **Near-field blind zone.** A Mid-360 sees down to -7°: mounted 0.53 m above the floor it sees
  a 10 cm object only beyond ~3.5 m. The memory keeps objects seen earlier, but an object that
  appears inside the zone (placed there, or the robot turned on next to it) is not seen. Use a
  pitched mount or a near-field sensor (bumper, ToF, 2D scanner) where this matters.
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

| Parameter                                                                 | Default                     |                                                                                                                      |
| ------------------------------------------------------------------------- | --------------------------- | -------------------------------------------------------------------------------------------------------------------- |
| `input.type`                                                              | `livox`                     | `livox` (raw CustomMsg on `input.livox_topic`) or `pointcloud2` (`input.pointcloud_topic`, frame fixed to the robot) |
| `input.frame`                                                             | `livox_frame`               | sensor frame when the header has none                                                                                |
| `input.timeout_sec`                                                       | `0.5`                       | no usable cloud this long: BLOCKED                                                                                   |
| `front.num_sectors` / `fov_deg` / `range_max` / `k`                       | `32` / `180` / `8.0` / `2`  | avoidance scan, centred ahead; `fov_deg: 360` with `num_sectors: 72` for 360 deg avoidance (reversing)               |
| `safety.enabled` / `num_sectors` / `range_max` / `k`                      | `true` / `72` / `4.0` / `2` | protective field scan                                                                                                |
| `filter.level_source`                                                     | `tf`                        | `tf`: level with odom -> base (missing: BLOCKED); `none`: base assumed level                                         |
| `filter.height_min` / `height_max`                                        | `0.10` / `1.60`             | band above the floor (m)                                                                                             |
| `filter.self_margin`                                                      | `0.05`                      | footprint margin of the self filter (m)                                                                              |
| `filter.ground_segmentation`                                              | `false`                     | per-cell floor height                                                                                                |
| `filter.drop_adhesion_noise` / `drop_particle_noise` / `drop_other_noise` | `true` / `true` / `false`   | Livox tag fields                                                                                                     |
| `memory.enabled` / `memory_sec` / `radius`                                | `true` / `10.0` / `5.0`     | obstacle memory                                                                                                      |
| `memory.lower_fov_deg`                                                    | `-7.0`                      | lowest beam (near-field zone)                                                                                        |
| `blind.min_points` / `regions` / `min_region_points`                      | `100` / `4` / `0`           | blindness                                                                                                            |
| `publish_markers`                                                         | `true`                      | `perception/obstacles`                                                                                               |

## ArUco markers

`aruco_detector_node` (OpenCV `cv2.aruco`, 4.2 to 4.7+ APIs) detects the markers of `ids` in
`dictionary` on the rectified, throttled camera (mono8, rgb8, bgr8, rgba8, bgra8), estimates
each pose with `solvePnP` (IPPE_SQUARE, edge length `sizes`) and broadcasts
`<image frame> -> <frames>` at the image stamp, turned into the apriltag_ros convention (z
toward the viewer, x to its left, y down). Poses beyond `max_distance` are dropped. The default
publishes marker 4 of `DICT_4X4_50` (15 cm) as `charging_dock`, the frame dharma_navigation's
`docking_node` docks onto:

```yaml
aruco_detector_node:
  ros__parameters:
    dictionary: DICT_4X4_50
    ids: [4, 2]
    frames: [charging_dock, base_map]
    sizes: [0.15, 0.15]
```

## Launch

```bash
ros2 launch dharma_perception perception.launch.py robot_params:=robot.yaml
ros2 launch dharma_perception perception.launch.py fiducials:=false params_file:=site.yaml
ros2 topic hz /perception/safety_scan
```

| Argument                       | Default                    |                                                                  |
| ------------------------------ | -------------------------- | ---------------------------------------------------------------- |
| `params_file`                  |                            | parameters on top of the package defaults                        |
| `robot_params`                 |                            | the product's robot profile (`/**: ros__parameters: robot: ...`) |
| `use_sim_time`                 |                            | `true` in simulation (empty: not set)                            |
| `log_level`                    | `info`                     |                                                                  |
| `fiducials`                    | `true`                     | `apriltag_throttle` + the tag detector                           |
| `fiducials_detector`           | `apriltag`                 | `apriltag` (`apriltag_ros`) or `aruco` (`aruco_detector_node`)   |
| `camera_image` / `camera_info` | `/camera/camera/color/...` | camera topics                                                    |
| `draw_tags`                    | `false`                    | `apriltag_draw_node` (debug, needs that package)                 |

## Build

Needs [`dharma_utils`](https://github.com/DarmawanRobotics/dharma_utils) and
[`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces) (`deps.repos`);
`livox_ros_driver2` and `apriltag_ros` at runtime for the Livox input and fiducials. Runs on ROS 2
Foxy (Python 3.8), Humble and Jazzy; on Foxy (Ubuntu 20.04) install loguru with `pip3 install
loguru`.

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_perception.git
vcs import . < dharma_perception/deps.repos
cd ~/ws && rosdep install --from-paths src --ignore-src -y --skip-keys livox_ros_driver2
colcon build && colcon test && colcon test-result --verbose
```

Tests: `test/unit` (core, no ROS), `test/ros` (in-process node tests; the Livox path is fed
serialized bytes through the node's raw callback, so it runs without `livox_ros_driver2`),
`test/test_style.py`. Lint: `pre-commit run --all-files`.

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
[rviz](https://github.com/DarmawanRobotics/dharma_rviz) ·
[sim](https://github.com/DarmawanRobotics/dharma_sim).

A robot product pins released versions in its `.repos` file (vcstool) and passes its robot and
site values in its own parameter files, on top of the package defaults in `config/`. Releases
follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_perception is released under the [Apache License 2.0](LICENSE).
