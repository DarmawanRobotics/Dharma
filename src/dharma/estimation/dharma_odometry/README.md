<div align="center">

# dharma_odometry

**LiDAR-inertial odometry behind one launch: FAST-LIO2, Leg-KILO or an external estimator, a
start gate that waits for a still and level IMU, and a monitor that says when the odometry can
no longer be trusted.**

[![CI](https://github.com/DarmawanRobotics/dharma_odometry/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_odometry/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Nodes](#nodes) · [Monitor](#monitor) · [Parameters](#parameters) · [Launch](#launch) ·
[Leg-KILO](#leg-kilo) · [Build](#build) · [Docs](docs/README.md)

</div>

---

The estimator publishes its odometry (`odom_topic`; FAST-LIO: `camera_init → body` and
`/Odometry`), starting from wherever the robot
is at launch. It drifts slowly; dharma_localization keeps `map → odom` on top of it (the product
bringup starts both). The defaults name no sensor and no estimator: the topics come from the
robot file and the estimator preset, which the bringup hands to the nodes.

## Nodes

`odometry.launch.py` starts:

| Part                    | Role                                                                                                                                                                                                                 |
| ----------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| estimator               | `method:=external` (default) when a simulator or another estimator publishes the odometry, `fast_lio` or `leg_kilo` ([below](#leg-kilo))                                                                             |
| `wait_still`            | launch prefix of the estimator: holds its start, and every respawn, until the IMU is still and level (at most `max_tilt_deg`, 3 deg), since both estimators take gravity and the IMU biases from their first samples |
| `odometry_monitor_node` | `odometry/status` and `odometry/restarted`, see [Monitor](#monitor); `odometry/trip`, see [Trip](#trip)                                                                                                              |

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
  thresholds. Off without `leg_odom_topic` or while it is silent.
- **Tilt.** While the IMU is still, `tilt` is the roll / pitch of the body in odom. The gravity
  measured by the IMU, rotated into odom, gives the tilt of odom itself: above `tilt.max_deg`
  the estimator started tilted and z drifts with distance. A robot standing on a ramp tilts its
  body, not odom, and stays `OK`.
- **IMU axes.** Both `wait_still` and the monitor read the IMU in the axes of the estimator
  body, `robot.odometry.urdf_frame`. Empty (the default), the IMU axes are the body axes
  (FAST-LIO, Leg-KILO: the body is the IMU). Set, each sample is rotated by the TF
  `urdf_frame <- IMU frame`, where the IMU frame is `robot.sensors.imu.<robot.odometry.imu>.frame`
  or, empty, the `frame_id` of the message; so a tilted or upside-down IMU passes the still gate
  on a level robot. While that TF is missing the samples are not used: `wait_still` holds the
  start and names the missing transform (until `timeout_sec`), the monitor measures no tilt and
  warns.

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

The Dharma console's menuconfig ([dharma_console](https://github.com/DarmawanRobotics/dharma_console))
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
ros2 launch dharma_odometry odometry.launch.py method:=leg_kilo params_file:=my_leg_kilo_params.yaml  # see Leg-KILO
ros2 topic echo /odometry/status
```

Parameters are applied as `[config/odometry_params.yaml, robot_params, params_file, site_config,
{non-empty arguments}]`; an empty argument never overrides a file, and a file argument that is set
but does not exist fails the launch. A boolean argument takes `true`, `1`, `yes`, `on` or `false`,
`0`, `no`, `off`; any other word fails the launch with the argument's name. The launch file leaves
this to `dharma_utils.ros.launch`, so every Dharma package reads its arguments the same way.

| Argument                                       | Default                   |                                                                         |
| ---------------------------------------------- | ------------------------- | ----------------------------------------------------------------------- |
| `method`                                       | `$ODOMETRY` or `external` | `external`, `fast_lio` or `leg_kilo`                                    |
| `params_file`                                  |                           | parameters on top of the defaults                                       |
| `robot_params`                                 |                           | robot profile (`robot.*`)                                               |
| `site_config`                                  |                           | site parameters on top (estimator, gate, monitor)                       |
| `use_sim_time`, `log_level`                    | , `info`                  |                                                                         |
| `save_map`                                     | `false`                   | keep the map while teaching (FAST-LIO PCD, Leg-KILO backend); RAM grows |
| `wait_still`                                   | `true`                    | hold the estimator (and every respawn) until the IMU is still           |
| `respawn`                                      | `true`                    | respawn a crashed estimator (the monitor always respawns)               |
| `leg_odom_topic`                               |                           | robot odometry for the speed test; empty: from the params files         |
| `fast_lio_params_file`, `leg_kilo_config_file` | [config/](config)         | a product passes its own tuned files                                    |
| `leg_kilo_viewer`                              | `false`                   | Leg-KILO viewer (needs a display)                                       |

FAST-LIO runs with `extrinsic_est_en: false`: the Mid-360 IMU is built in and factory calibrated.

[config/presets/fast_lio.yaml](config/presets/fast_lio.yaml) holds FAST-LIO's facts for a
bringup: the node and parameters that take the LiDAR and IMU topics, the input type of
`config/fast_lio.yaml`, one LiDAR and an IMU needed, and the `robot.odometry` values of its output
(`/Odometry` at 10 Hz, `camera_init -> body`, `/cloud_registered_body`), and the restart rules of
`odometry_monitor_node` (`odom_topic: /Odometry`, `restart.at_origin` on, `restart.after_gap`
off). For a method with a preset this launch file loads it after the defaults and before
`robot_params`, so `method:=fast_lio` on its own watches `/Odometry` and keeps the origin rule.
Since the preset sets `needs_imu: true`, `wait_still` refuses to start FAST-LIO while `imu_topic`
is empty (exit 2, an error that names `imu_topic`); set it, or pass `wait_still:=false` to start
unchecked.

## Leg-KILO

Optional: put the DarmawanRobotics fork of Leg-KILO (`legkilo`) in the workspace. The fork adds
what running headless on a robot needs: `--viewer=false`, `odom_frame` / `body_frame` (the same
frames as FAST-LIO), `publish_path: false`, `backend_enable`, the `/cloud_registered_body` output,
and `COLCON_IGNORE` on its bundled `livox_ros_driver2`.

It runs in LIO mode with `init_type: 2` (GravityAlignment: the start rotation aligns the mean
acceleration with gravity, so `camera_init` has z up; `1` is Identity). KILO mode adds leg
kinematics, but it needs per-foot contact forces that most robot drivers do not publish. While
mapping (`save_map:=true`) its backend runs: submaps, loop closure, recording.

Leg-KILO has no preset, and the defaults name no topic, so `method:=leg_kilo` on its own leaves
the monitor `LOST`. Pass a `params_file` that sets what a preset would: `odom_topic: /Odometry`
and `restart.at_origin: true` for `odometry_monitor_node` (it publishes `/Odometry` and starts
over at the identity pose), and `imu_topic` for `odometry_gate` and the monitor (the IMU of
`config/leg_kilo.yaml`), or `wait_still` starts it at once without the stillness check its LIO
initialisation needs.

## Build

Needs [`dharma_utils`](https://github.com/DarmawanRobotics/dharma_utils) and
[`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces), pulled in by
`deps.repos`. No estimator is a dependency: a product that chooses `method:=fast_lio` builds
`fast_lio` (FAST-LIO2, ROS 2 branch, GPL-2.0) with the Livox driver from source in the same
workspace; `method:=external` needs neither. Runs on ROS 2 Foxy (Python
3.8), Humble and Jazzy; on Foxy (Ubuntu 20.04) install loguru with `pip3 install loguru`, and note
that Foxy's launch cannot respawn (`respawn` has no effect there, a crashed node stays down).

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_odometry.git
vcs import . < dharma_odometry/deps.repos          # dharma_utils, dharma_interfaces
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one repository per part:
[utils](https://github.com/DarmawanRobotics/dharma_utils) ·
[interfaces](https://github.com/DarmawanRobotics/dharma_interfaces) ·
**odometry** ·
[localization](https://github.com/DarmawanRobotics/dharma_localization) ·
[perception](https://github.com/DarmawanRobotics/dharma_perception) ·
[mapping](https://github.com/DarmawanRobotics/dharma_mapping) ·
[navigation](https://github.com/DarmawanRobotics/dharma_navigation) ·
[health](https://github.com/DarmawanRobotics/dharma_health) ·
[console](https://github.com/DarmawanRobotics/dharma_console) ·
[rviz](https://github.com/DarmawanRobotics/dharma_rviz) ·
[sim](https://github.com/DarmawanRobotics/dharma_sim).

A robot product pins released versions in its `.repos` file (vcstool) and passes its robot and
site values in its own parameter files, on top of the package defaults in `config/`. Releases
follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_odometry is released under the [Apache License 2.0](LICENSE).
