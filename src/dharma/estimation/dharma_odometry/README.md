<div align="center">

# dharma_odometry

**LiDAR-inertial odometry behind one launch: FAST-LIO2 or an external estimator, a start
gate that waits for a still and level IMU, and a monitor that says when the odometry can
no longer be trusted.**

[![CI](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Nodes](#nodes) · [Monitor](#monitor) · [Parameters](#parameters) · [Launch](#launch) ·
[Methods](#methods) · [Build](#build)

</div>

---

The estimator publishes its odometry (`odom_topic`; FAST-LIO: `camera_init → body` and
`/Odometry`), starting from wherever the robot
is at launch. It drifts slowly; dharma_localization keeps `map → odom` on top of it (the product
bringup starts both). The defaults name no sensor and no estimator: the topics come from the
robot file and the estimator preset, which the bringup hands to the nodes.

## Nodes

`odometry.launch.py` starts:

| Part                    | Role                                                                                                                                                                                                                |
| ----------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| estimator               | `method:=external` (default) when a simulator or another estimator publishes the odometry, or a registered method such as `fast_lio`, see [Methods](#methods)                                                       |
| `wait_still`            | launch prefix of the estimator: holds its start, and every respawn, until the IMU is still and level (at most `max_tilt_deg`, 3 deg), since the estimator takes gravity and the IMU biases from their first samples |
| `odometry_monitor_node` | `odometry/status` and `odometry/restarted`, see [Monitor](#monitor); `odometry/trip`, see [Trip](#trip)                                                                                                             |

| Interface                       | Type                                        |                                                                                        |
| ------------------------------- | ------------------------------------------- | -------------------------------------------------------------------------------------- |
| odometry (`odom_topic`)         | `nav_msgs/Odometry`                         | estimator (FAST-LIO: `/Odometry`, `camera_init → body`) (input)                        |
| leg odometry (`leg_odom_topic`) | `nav_msgs/Odometry`                         | the robot's own speed, optional (input)                                                |
| IMU (`imu_topic`)               | `sensor_msgs/Imu`                           | stillness and tilt (input)                                                             |
| `odometry/status`               | `dharma_interfaces/OdometryStatus`, latched | `state` (`INITIALIZING`, `OK`, `DEGRADED`, `LOST`), `speed` m/s, `tilt` rad, `message` |
| `odometry/restarted`            | `std_msgs/Empty`                            | the odom frame broke (a jump or a restart): `map → odom` must be re-estimated          |
| `odometry/trip`                 | `dharma_interfaces/TripStatus`, latched     | distance, moving time, speed now, average and top speed since the last reset           |
| `odometry/trip_reset`           | `std_srvs/Trigger` (service)                | start the trip again from zero                                                         |

## Monitor

| State          | When                                                                                                                                                                                                          |
| -------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `INITIALIZING` | no odometry on `odom_topic` yet (wait_still is holding the estimator)                                                                                                                                         |
| `LOST`         | `odom_topic` not set (the message names it); no odometry on `odom_topic` for `stale_sec`; a jump (a step faster than `jump.speed_factor` × the robot speed limit `robot.limits`) or a restart, for `hold_sec` |
| `DEGRADED`     | \|z\| above `max_z_drift_m` on a flat floor; odom tilted against gravity by more than `tilt.max_deg` while standing still; the speed test in alarm                                                            |
| `OK`           | otherwise                                                                                                                                                                                                     |

- **Jump and restart.** `odometry/restarted` is sent for the breaks of the odom frame that two
  consecutive poses show, because `map → odom` is void after them:

  - a **jump**: a step longer than `jump.min_step_m` that the robot cannot have made in the time
    between the two stamps, at `jump.speed_factor` × its speed limit (`robot.limits`), wherever
    the step ends;
  - with `restart.at_origin` (default off, on in the FAST-LIO preset), a pose **back at the origin**
    (`restart.origin_radius_m`, `restart.origin_yaw_deg`) after a message gap of
    `restart.gap_sec` or after a jump: an estimator that starts over at the identity pose
    (FAST-LIO: respawn, wait_still);
  - with `restart.after_gap` (default off), **any pose after a gap** of `restart.gap_sec`: an
    estimator that starts over wherever it is after a silence;
  - a **stamp going back**: a simulation or a bag that starts over.

  After a silence the step is judged against the whole gap, so a pose the robot can have reached
  meanwhile is motion, not a jump. The first pose has nothing to be judged against, and a
  non-finite pose is skipped: the next one is judged against the last finite one. Yaw alone
  never counts, so turning in place next to the start pose is not a restart. After either, the
  speed test starts over. A restart also forgets the tilt; a jump keeps it until the next
  standstill measures it again, since a step of the pose does not level the frame.

  Not every break shows in the poses. No signal is sent for:

  - with `restart.after_gap` off, an estimator that starts over **away from the origin** after a
    silence, at a pose the robot can have reached meanwhile (within `jump.speed_factor` × its speed limit × the length of the
    silence): it looks like motion;
  - a monitor that **starts together with the estimator**: its first pose is no event;
  - a **stamp that leaps forward**: the allowed step grows with the time between the two stamps
    and can hide a jump at that moment.

- **Speed test.** `r = v_lio − v_leg` (planar speeds), `χ² = r² / (σ_lio² + σ_leg²)`, one-sided
  CUSUM `s = max(0, s + χ² − κ)`, alarm while `s > h`. σ are the sensor standard deviations
  (`speed.sigma_*`), κ and h `speed.cusum_drift` / `speed.cusum_threshold`; no per-robot speed
  thresholds. Off without `leg_odom_topic` or while it is silent. When `odom_topic` and
  `leg_odom_topic` resolve to one topic (the S10's own odometry), one subscription feeds both
  checks, the pose first.
- **Tilt.** While the IMU is still, `tilt` is the roll / pitch of the body in odom. The gravity
  measured by the IMU, rotated into odom, gives the tilt of odom itself: above `tilt.max_deg`
  the estimator started tilted and z drifts with distance. A robot standing on a ramp tilts its
  body, not odom, and stays `OK`.
- **IMU axes.** Both `wait_still` and the monitor read the IMU in the axes of the estimator
  body, `robot.odometry.urdf_frame`. Empty (the default), the IMU axes are the body axes
  (FAST-LIO: the body is the IMU). Set, each sample is rotated by the TF
  `urdf_frame <- IMU frame`, where the IMU frame is `robot.sensors.imu.<robot.odometry.imu>.frame`
  or, empty, the `frame_id` of the message; so a tilted or upside-down IMU passes the still gate
  on a level robot. While that TF is missing the samples are not used: `wait_still` holds the
  start and names the missing transform (until `timeout_sec`), the monitor measures no tilt and
  warns. That transform is a URDF mount: the monitor listens to `/tf_static` only, never to `/tf`
  (`TF_DYNAMIC = False`), and with `urdf_frame` empty it creates no TF listener at all.
- **Executor.** The monitor spins on rclpy's events executor where rclpy has one (Jazzy; Foxy and
  Humble keep the single-threaded executor): the IMU and the odometry arrive hundreds of times a
  second. `DHARMA_EVENTS_EXECUTOR=0` turns it off (see dharma_utils).

## Trip

`odometry/trip` counts how far the robot went and how fast since the last reset
(`ros2 service call /odometry/trip_reset std_srvs/srv/Trigger`), from the estimator poses of
`odom_topic`, so it also counts while nobody watches. The totals are written to `trip.file`
(`~/.dharma/trip.json`, at most every `trip.save_sec`, at once on a reset and at shutdown) and
continue after a restart.

- **Distance** is planar (x, y) and grows by whole steps of `trip.step_m` (5 cm): the pose noise
  of a standing robot adds nothing.
- **Moving time** is the time between two counted steps covered at `trip.moving_mps` or faster;
  **average** is distance / moving time, the speed while the robot walks.
- **Speed** is the straight distance over the last `trip.window_sec` (0 below `trip.moving_mps`
  and until the window is nearly full); **top speed** is its highest value.
- Nothing is counted across a gap: silence longer than `trip.gap_sec`, a step faster than
  `trip.max_mps`, or a jump or restart of the estimator (see [Monitor](#monitor)).

## Parameters

Defaults in the dataclasses (`dharma_odometry/core/config.py`), sensor values in
[config/odometry_params.yaml](config/odometry_params.yaml). All are validated on start and on
`ros2 param set`; both nodes also read the shared `robot.*` profile.

Every node section of the files in [config/](config) is keyed `/**/<node>` (for example
`/**/odometry_monitor_node`), so it reaches its node under any namespace (`/robot1/...`) as well.
A product file may use either form. Foxy matches only `/**` and a node's full name; there
`odometry.launch.py` hands each node, the `wait_still` gate (which runs at the root namespace)
included, its own copy of every parameter file it reads (defaults, preset, robot, params,
site), with the node's `/**/<node>` sections resolved in file order as Galactic and later do.

The Dharma console's menuconfig ([dharma_console](../../system/dharma_console))
lists these parameters, typed and checked (`console.py`, entry point `dharma.console`).

<details>
<summary><b>wait_still (node <code>odometry_gate</code>)</b></summary>

| Parameter         | Default |                                                                                                      |
| ----------------- | ------- | ---------------------------------------------------------------------------------------------------- |
| `imu_topic`       | `""`    | IMU topic; empty: start at once, with a warning (refused for an estimator whose preset needs an IMU) |
| `still_sec`       | `2.0`   | this long without motion before the start [s]                                                        |
| `max_gyro_rad_s`  | `0.03`  | largest angular rate in the window [rad/s]                                                           |
| `max_acc_rel_std` | `0.01`  | std of \|acc\| / mean \|acc\| (unit-free: m/s² or g)                                                 |
| `max_tilt_deg`    | `3.0`   | gravity against the body z axis; 0: off [deg]                                                        |
| `min_samples`     | `20`    | IMU samples needed in the window                                                                     |
| `timeout_sec`     | `60.0`  | start anyway (with an error); 0: wait forever [s]                                                    |

</details>

<details>
<summary><b>odometry_monitor_node</b></summary>

| Parameter                                                                           | Default                     |                                                              |
| ----------------------------------------------------------------------------------- | --------------------------- | ------------------------------------------------------------ |
| `odom_topic`                                                                        | `""`                        | estimator odometry; empty: LOST, naming the parameter        |
| `leg_odom_topic`                                                                    | `""`                        | robot leg / wheel odometry for the speed test; empty: off    |
| `imu_topic`                                                                         | `""`                        | IMU for the tilt, rotated into the body axes; empty: no tilt |
| `status_period_sec`                                                                 | `0.2`                       | odometry/status period [s]                                   |
| `stale_sec`                                                                         | `0.5`                       | no odometry this long: LOST [s]                              |
| `hold_sec`                                                                          | `5.0`                       | a jump or restart stays LOST this long [s]                   |
| `max_z_drift_m`                                                                     | `0.5`                       | \|z\| above this is DEGRADED (flat floor); 0: off [m]        |
| `restart.at_origin`                                                                 | `false`                     | the origin after a gap or a jump is a restart (FAST-LIO)     |
| `restart.after_gap`                                                                 | `false`                     | any pose after a gap is a restart, wherever it is            |
| `restart.gap_sec`                                                                   | `2.0`                       | a message gap this long counts as a gap [s]                  |
| `restart.origin_radius_m`                                                           | `0.05`                      | a pose this close to the origin is at the origin [m]         |
| `restart.origin_yaw_deg`                                                            | `1.0`                       | and with this little yaw [deg]                               |
| `jump.speed_factor`                                                                 | `3.0`                       | a step faster than this times the robot speed limit …        |
| `jump.min_step_m`                                                                   | `0.3`                       | … and longer than this is a jump [m]                         |
| `speed.window_sec`                                                                  | `0.5`                       | estimator speed from the poses of this window [s]            |
| `speed.sigma_lio_mps`                                                               | `0.05`                      | std of the estimator speed [m/s]                             |
| `speed.sigma_leg_mps`                                                               | `0.15`                      | std of the leg / wheel odometry speed [m/s]                  |
| `speed.cusum_drift`                                                                 | `3.84`                      | κ, subtracted from every χ² (χ²(1) 95 %)                     |
| `speed.cusum_threshold`                                                             | `20.0`                      | h: the CUSUM above this is a mismatch                        |
| `speed.leg_timeout_sec`                                                             | `0.3`                       | older leg odometry is not compared [s]                       |
| `tilt.max_deg`                                                                      | `5.0`                       | odom z against gravity above this; 0: off [deg]              |
| `tilt.still_sec`, `tilt.max_gyro_rad_s`, `tilt.max_acc_rel_std`, `tilt.min_samples` | `1.0`, `0.03`, `0.01`, `20` | when the IMU counts as still for the tilt                    |
| `trip.enabled`                                                                      | `true`                      | odometry/trip and odometry/trip_reset                        |
| `trip.file`                                                                         | `~/.dharma/trip.json`       | totals kept across restarts; empty: not kept                 |
| `trip.step_m`                                                                       | `0.05`                      | distance grows in steps of this (pose noise: 0) [m]          |
| `trip.window_sec`                                                                   | `1.0`                       | the current speed over this window [s]                       |
| `trip.moving_mps`                                                                   | `0.05`                      | slower counts as standing (moving time, speed 0) [m/s]       |
| `trip.gap_sec`                                                                      | `1.0`                       | a longer pose gap counts nothing across it [s]               |
| `trip.max_mps`                                                                      | `3.0`                       | a faster step is a jump, not travelled [m/s]                 |
| `trip.period_sec`                                                                   | `0.5`                       | odometry/trip period [s]                                     |
| `trip.save_sec`                                                                     | `10.0`                      | totals written at most this often [s]                        |

</details>

## Launch

```bash
ros2 launch dharma_odometry odometry.launch.py                   # external: monitor only
ros2 launch dharma_odometry odometry.launch.py method:=fast_lio  # FAST-LIO2
ros2 topic echo /odometry/status
```

Parameters are applied as `[config/odometry_params.yaml, robot_params, params_file, site_config,
{non-empty arguments}]`; an empty argument never overrides a file, and a file argument that is set
but does not exist fails the launch. A boolean argument takes `true`, `1`, `yes`, `on` or `false`,
`0`, `no`, `off`; any other word fails the launch with the argument's name. The launch file leaves
this to `dharma_utils.ros.launch`, so every Dharma package reads its arguments the same way.

| Argument                    | Default                                 |                                                                 |
| --------------------------- | --------------------------------------- | --------------------------------------------------------------- |
| `method`                    | `$ODOMETRY` or `external`               | a registered method: `external`, `fast_lio`, ...                |
| `params_file`               |                                         | parameters on top of the defaults                               |
| `robot_params`              |                                         | robot profile (`robot.*`)                                       |
| `site_config`               |                                         | site parameters on top (estimator, gate, monitor)               |
| `use_sim_time`, `log_level` | , `info`                                |                                                                 |
| `save_map`                  | `false`                                 | keep the estimator map when teaching (FAST-LIO: PCD); RAM grows |
| `wait_still`                | `true`                                  | hold the estimator (and every respawn) until the IMU is still   |
| `respawn`                   | `true`                                  | respawn a crashed estimator (the monitor always respawns)       |
| `leg_odom_topic`            |                                         | robot odometry for the speed test; empty: from the params files |
| `fast_lio_params_file`      | [config/estimators/](config/estimators) | a product passes its own tuned file (`params_argument`)         |

FAST-LIO runs with `extrinsic_est_en: false`: the Mid-360 IMU is built in and factory calibrated.

[config/estimators/fast_lio.yaml](config/estimators/fast_lio.yaml) is FAST-LIO for a Livox
Mid-360 (`preprocess.lidar_type` 1, the Livox `CustomMsg`), so the preset's `input_type` is
`livox_custom`. A robot with another LiDAR describes it as `pointcloud2` and gives FAST-LIO a file
of its own in `robot.odometry.params_file`, which the bringup passes as `fast_lio_params_file`
(while it is empty the bringup stops, naming it):
`lidar_type` 5 for RoboSense (a float64 absolute `timestamp` per point; the scan starts at its
earliest point, so a cloud merged from several LiDARs works too), 2 for Velodyne, 3 for Ouster,
4 for a Mid-360 that publishes PointCloud2. The DEEP Robotics Lynx S10, two RoboSense Airy merged
into `/LIDAR/POINTS`, runs `fast_lio/config/s10_airy.yaml` of the FAST_LIO in the hub's
`external.repos` ([Robot Profile](../../../../docs/guide/Robot-Profile.md#fast-lio-with-a-lidar-that-is-not-a-livox)).

[config/presets/fast_lio.yaml](config/presets/fast_lio.yaml) holds FAST-LIO's facts for a
bringup: the node and parameters that take the LiDAR and IMU topics, the input type of
[config/estimators/fast_lio.yaml](config/estimators/fast_lio.yaml), one LiDAR and an IMU needed,
and the `robot.odometry` values of its output (`/Odometry` at 10 Hz, `camera_init -> body`,
`/cloud_registered_body`), and the restart rules of `odometry_monitor_node`
(`odom_topic: /Odometry`, `restart.at_origin` on, `restart.after_gap` off). For a method with a
preset this launch file loads it after the defaults and before `robot_params`, so
`method:=fast_lio` on its own watches `/Odometry` and keeps the origin rule. Since the preset sets
`needs_imu: true`, `wait_still` refuses to start FAST-LIO while `imu_topic` is empty (exit 78,
`EX_CONFIG` of sysexits.h, with an error that names `imu_topic`); set it, or pass
`wait_still:=false` to start unchecked. The launch does not respawn a start that exits with 78,
since the gate would refuse it on every try; any other exit, an estimator's own exit 2 included,
respawns as before.

## Methods

The estimator of `method:=<name>` is declared, not coded in the launch file: each method is one
YAML descriptor, and the launch reads the registry of all of them. An estimator is a third-party
package built in the vendor workspace, so a descriptor says how to start it and is no dependency
on it. This package ships [config/methods/](config/methods):

| Method     | Starts                                               | Preset                                                       |
| ---------- | ---------------------------------------------------- | ------------------------------------------------------------ |
| `external` | nothing: a simulator or another estimator publishes  |                                                              |
| `fast_lio` | `fast_lio/fastlio_mapping` as `fastlio_mapping_node` | [config/presets/fast_lio.yaml](config/presets/fast_lio.yaml) |

```yaml
# config/methods/<name>.yaml (the file stem is the method name: lowercase, digits, _)
description: what the method is
estimator: # leave out when the launch starts nothing (as external)
  package: my_lio
  executable: my_lio_node
  node: my_lio_node # node name; parameter files key it '/**/my_lio_node'
  params_file: config/estimators/my_lio.yaml # relative to the package's share, or absolute
  params_argument: my_lio_params_file # optional: a launch argument that replaces params_file
  save_map_parameter: map.save # optional: the estimator parameter save_map:= sets
  remappings: # optional, from: to
    points: /lidar/points
preset: config/presets/my_lio.yaml # optional, relative to the share; see the FAST-LIO preset
publishes: # optional, keyed as robot.odometry: what the rest of the stack consumes
  topic: /my_lio/odometry
  cloud_topic: /my_lio/cloud
  world_frame: my_lio_init
  body_frame: my_lio_body
```

The estimator node runs behind the `wait_still` gate with the respawn rule of the launch, and gets
`[params_file or <params_argument>, site_config, {save_map_parameter, use_sim_time}]`. The preset
is loaded after the defaults as for FAST-LIO; `publishes` must agree with the preset's
`robot.odometry` when both are set, and without a preset the bringup puts it under the robot file.
An unknown key, a missing `params_file` or `preset`, or a name registered twice fails the launch
with the file named; an unknown method fails with the list of registered methods.

Another package adds methods without touching this one: it installs its descriptors and an ament
resource index entry of type `dharma_odometry_methods` named after the package, whose lines are descriptor files
or directories relative to its share (`#` starts a comment). This package registers itself the same
way ([resource/methods/dharma_odometry](resource/methods/dharma_odometry)). In a `setup.py`:

```python
data_files = (
    [
        (
            'share/ament_index/resource_index/dharma_odometry_methods',
            ['resource/methods/my_lio_methods'],
        ),
        ('share/my_lio_methods/config/methods', ['config/methods/my_lio.yaml']),
        ('share/my_lio_methods/config/estimators', ['config/estimators/my_lio.yaml']),
    ],
)
```

or with CMake: `ament_index_register_resource(dharma_odometry_methods CONTENT "config/methods")`
plus an `install(DIRECTORY config DESTINATION share/${PROJECT_NAME})`.
`dharma_odometry.methods.discover()` returns the registry (name -> `Method`), read once per
process and `AMENT_PREFIX_PATH`; the bringup checks
`odometry:=` and `robot.odometry.method` against the same names.

## Build

Needs [`dharma_utils`](../../core/dharma_utils) and
[`dharma_interfaces`](../../core/dharma_interfaces), in the same
workspace. No estimator is a dependency (a [method](#methods) only describes how to start it):
a product that chooses `method:=fast_lio` builds
`fast_lio` (FAST-LIO2, ROS 2 branch, GPL-2.0; the fork in the hub's `external.repos`) from source
in the same workspace, with the Livox driver for a Livox LiDAR (`scripts/setup.sh install livox
external`) or without it for another (`scripts/setup.sh install fast_lio`); `method:=external`
needs neither. Runs on ROS 2 Foxy (Python
3.8), Humble and Jazzy; on Foxy (Ubuntu 20.04) install loguru with `pip3 install loguru`.

```bash
cd Dharma                          # the hub workspace: the stack is in src/dharma
rosdep install --from-paths src --ignore-src -y --skip-keys "livox_ros_driver2 fast_lio"
colcon build --packages-up-to dharma_odometry
colcon test --packages-select dharma_odometry
```

Code: `dharma_odometry/core/` is pure Python (stillness, restart detection, speed residual,
monitor), the nodes are thin `DharmaNode` wrappers; `dharma_odometry/methods.py` reads and
checks the method descriptors. Config: `config/odometry_params.yaml` holds the defaults of the
gate and the monitor, `config/methods/` the method descriptors, `config/presets/` the estimator
presets and `config/estimators/` the estimators' own parameter files.

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one folder per part in the hub:
[utils](../../core/dharma_utils) ·
[interfaces](../../core/dharma_interfaces) ·
**odometry** ·
[localization](../dharma_localization) ·
[perception](../../perception/dharma_perception) ·
[mapping](../dharma_mapping) ·
[navigation](../../navigation/dharma_navigation) ·
[control](../../navigation/dharma_control) ·
[neupan](../../navigation/dharma_neupan) ·
[health](../../system/dharma_health) ·
[console](../../system/dharma_console) ·
[bringup](../../system/dharma_bringup) ·
[bridge](../../system/dharma_bridge) ·
[rviz](../../tools/dharma_rviz) ·
[sim](../../tools/dharma_sim).

A robot runs a Dharma release (a checkout of a hub tag) with its own config folder
and passes its robot and site values in its own parameter files, on top of the package defaults
in `config/`. Releases follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_odometry is released under the [Apache License 2.0](LICENSE).
