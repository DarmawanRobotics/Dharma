<div align="center">

# dharma_localization

**`map → odom` from an EKF: fiducials in view, operator pose estimates, the charging pile and
optional scan matching correct the odometry, through a gate that grows with the uncertainty.**

[![CI](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Node](#node) · [Estimator](#estimator) · [Launch](#launch) · [Build](#build)

</div>

---

A map's frame is the frame its tags were recorded in: a tag in view puts the robot back on that
map wherever it starts. Any marker detector works as long as it publishes each marker frame on TF
under the camera that saw it (`apriltag_ros` today). The camera is the TF parent of the tag frame,
so no parameter names it and a robot may have several cameras; `base_link → camera` must be in
the URDF (static). A tag frame only published on `/tf_static` is not a detection.

```
map → odom → lio_odom_frame → lio_body_frame → base_link   (FAST-LIO: camera_init, body)
```

## Node

`localization_node` bridges the LiDAR-inertial odometry into this tree with two static
transforms: `odom → lio_odom_frame = L · T_base_imu` and
`lio_body_frame → base_link = T_base_imu⁻¹`, where `T_base_imu` comes from the URDF and `L` is the roll and pitch of the base at the odometry start,
measured by the IMU while standing still. So `odom` is **gravity-aligned** (z up, x the start
heading) and starts at `base_link`. Each IMU sample is turned into the axes of `imu_frame` by the
static TF from its header frame, so an IMU mounted in any orientation levels; a sample whose frame
has no TF to `imu_frame` is ignored with a warning (an empty frame counts as `imu_frame`). So the
IMU's header frame must be in the URDF: `livox_ros_driver2` stamps its IMU `livox_frame`, so a
Livox robot needs `livox_frame` next to `livox_imu_frame`. Without it the bridge goes up unleveled
after `leveling.timeout_sec` (never with `0`), and the warning names the missing frame. After
`odometry/restarted` it is leveled again for the new start. `map → odom` is broadcast on `/tf`
at `publish_hz`.

How odometry reaches the node is `robot.odometry.mode`, from the robot description:

| Mode     | Odometry                                                      | The node publishes                        |
| -------- | ------------------------------------------------------------- | ----------------------------------------- |
| `bridge` | the estimator's own TF edge `lio_odom_frame → lio_body_frame` | the leveled static bridge above (default) |
| `tf`     | `odom → base_link` already on TF (the robot's own odometry)   | no static transform; no IMU, no leveling  |
| `topic`  | a `nav_msgs/Odometry` topic (`robot.odometry.topic`)          | `odom → base_link` on `/tf`, at its stamp |

Mode `bridge` needs `lio_odom_frame`, `lio_body_frame` and `imu_frame`, which have no defaults:
the bringup derives them from the robot description (`robot.odometry.world_frame`, `body_frame`,
`urdf_frame`). While one is empty the bridge does not start, the node logs an error and
`localization/status` stays `NONE` with a message that names the empty parameters. An empty
`leveling.imu_topic` (no default either) turns leveling off with a warning, so the bridge goes up
unleveled at once instead of waiting for `leveling.timeout_sec`.

In modes `tf` and `topic` the `lio_*` frames, `imu_frame` and `leveling.*` are not used, and an
`odometry/restarted` only resets `map → odom`. In mode `topic` the node reads
`robot.odometry.topic`, or the driver's odometry (`robot.driver.namespace` and `odom_topic`, so
`/robot/odom` by default) when it is empty; with both empty it refuses to start and names the
parameter. The pose of each message is broadcast as `odom → base_link` (the robot frames) at the
message stamp, or now when the stamp is zero. Other frames in the message are taken as the robot
frames with a warning, so nothing else may broadcast `odom → base_link`. A message with a
non-finite position, or an orientation that is not finite or not a unit quaternion (an unset,
all-zero one included), is dropped with a warning and never reaches `/tf`. When no valid message
has arrived for 5 periods of `robot.odometry.rate_hz` (1 s when it is `0`), the odometry is
stale: the node logs an error, stops tracking until messages resume, and `localization/status`
reports `UNCERTAIN` (`NONE` while not localized) with a message that names the topic.

In mode `topic` the node looks up its own `odom → base_link` in a buffer of its own (10 s, like
its TF listener) that keeps what it broadcasts, so it reads `/tf` and `/tf_static` only when
another frame is needed: tag detections and scan matching (modes `tf` and `bridge` always read
them). Tag detections are polled at `tag.update_hz` only while a tag is looked for: with surveyed
tags, or while `record_tags` or `record_tag` records. The poll stops itself at its next run once
none is looked for; the services only start it (a cancel from another callback group could meet
the executor's take of the timer, an error that ends the node on Foxy).

| Interface                       | Type                                            |                                                                                            |
| ------------------------------- | ----------------------------------------------- | ------------------------------------------------------------------------------------------ |
| `localization/start`            | `std_srvs/Trigger`                              | localize from a tag in view, **explicitly** (no gate)                                      |
| `localization/reset`            | `std_srvs/Trigger`                              | forget `map → odom`; tags in view localize again                                           |
| `localization/assume_origin`    | `std_srvs/Trigger`                              | `map → odom` = identity: a new map starts at the odometry origin                           |
| `localization/record_tags`      | `std_srvs/Trigger`                              | average the map pose of the visible tags the file declares and merge them into it          |
| `localization/record_tag`       | `dharma_interfaces/RecordTag`                   | wait for one declared tag in view, record it alone and merge its map pose into the file    |
| `localization/load_tags`        | `dharma_interfaces/LoadFile`                    | switch the tags file (inside `sites_dir`); `create` starts an empty one                    |
| `localization/record_dock_pose` | `std_srvs/Trigger`                              | on the pile, localized: record this pose as the site's docked pose                         |
| `localization/status`           | `dharma_interfaces/LocalizationStatus`, latched | `NONE` / `LOCALIZED` / `UNCERTAIN`, source, sigma_xy, sigma_yaw, since_correction, message |
| `localization/pose`             | `geometry_msgs/PoseWithCovarianceStamped`       | `map → base_link` with its planar covariance, while localized; route recording reads it    |
| `localization/tag_markers`      | `visualization_msgs/MarkerArray`, latched       | the known tags                                                                             |
| `odometry/restarted`            | `std_msgs/Empty`                                | the odometry started over: `map → odom` and the level are void (or the pose carried over)  |
| `initialpose`                   | `geometry_msgs/PoseWithCovarianceStamped`       | RViz 2D Pose Estimate (operator, trusted, no gate)                                         |
| the IMU (`leveling.imu_topic`)  | `sensor_msgs/Imu`                               | leveling, mode `bridge` only; an empty topic: no leveling                                  |
| `/robot/odom`                   | `nav_msgs/Odometry`                             | odometry (`robot.odometry.topic`, else the driver's), mode `topic` only                    |
| `map`, the cloud                | `OccupancyGrid`, `PointCloud2`                  | with `scan_match.enabled`, cloud `scan_match.cloud_topic` (empty: off, error)              |
| `/robot/charge_state`           | `std_msgs/String`, latched                      | the driver's charge_state (`dock.charge_state_topic`), `dock.enabled` only                 |
| `site/status`                   | `dharma_interfaces/SiteStatus`, latched         | the active site and its docked pose, `dock.enabled` only                                   |
| `site/set_dock_pose`            | `dharma_interfaces/SetDockPose` (client)        | records the docked pose with site_manager_node, `dock.enabled` only                        |

`record_tags` writes site anchors, so it refuses unless the state is `LOCALIZED`, and it never
records a tag the current `map → odom` was derived from (circular). It runs as a session over the
node's timers: `map → odom` keeps flowing while it records. A corrupt tags file is reported
(`success: false`) and left untouched; a `.bak` is kept on every write. It saves a pose only for
a tag the file still holds as it was at the start (frame, id, family, size), reading and writing
the file once under the lock the site manager also takes (dharma_utils `io.locked`): a tag
deleted, moved or resized meanwhile is left out
(`<frame> not saved: deleted or changed in the tags file meanwhile`).

The tags file (`<site>/tags.json`, dharma_utils `read_site_tags`) is keyed by TF frame. Each entry
declares the tag (`id`, `family`, `size` in m, `role`) and, once recorded, its map pose. The tags
to record are the ones the file declares, so a new tag is added to the file before `record_tags`
can survey it. Only surveyed tags localize; `localization/tag_markers` draws each plate with the
size the file declares. Recording keeps every declaration.

`localization/record_tag {frame, timeout_sec}` records one declared tag alone (the app's
`record_tag`, after the site manager declared it). It reads the tags file again first, so a tag
declared since the last `load_tags` is known (unless another `load_tags` switched the file
meanwhile), then waits up to `tag.record_wait_sec` (10 s) for the tag's first detection no
farther than `tag.max_distance_m`, records it over `tag.record_duration_sec` from there (from
the node's clock when that detection's stamp is older) and saves it with the rules of
`record_tags` (`LOCALIZED` only, never the tag `map -> odom` came from, `record_min_samples`,
`record_max_std_m`, `record_max_std_deg`). It answers the saved map pose (`x`, `y`, `z`; `yaw`
the way the printed tag faces), the detections averaged and their spread; nothing in view ends
it with `<frame> not in view closer than 4 m within 10 s`. One recording runs at a time
(`already recording`). `timeout_sec` > 0 (the bridge sends what is left of its own timeout)
shortens the wait so that the answer comes 1 s before it; a `timeout_sec` too short for
`record_duration_sec` is refused. A refusal because `map -> odom` comes from this tag sets
`circular`: a surveyed tag in view corrects the pose, so it is surveyed anew only after its pose
is cleared (the site manager's `declare_tag` with `replace`) and the robot is localized again
without it (the dock, another tag, a pose estimate).

### On the dock

With `dock.enabled` (off by default) the robot resting on its charging pile is a known map pose,
the site's **docked pose** (`<site>/dock_pose.json`, kept by site_manager_node, see
[dharma_mapping](../dharma_mapping)). The node then reads the driver's `charge_state`
(`dock.charge_state_topic`, under `robot.driver.namespace`: `/robot/charge_state` by default) and
`site/status`. The robot **rests on the pile** while the word is `charging`, a publisher is still
behind it and the odometry is fresh and has stayed within `dock.still_m` and `dock.still_deg` for
`dock.settle_sec`; a nudge starts a new settle window. An odometry silence of up to 1 s (a late
message, a stall of the driver's link) pauses the window: the time does not count and the stay
goes on, unless the odometry comes back moved (a new window); a longer silence ends the stay.
While the start waits on the pile, why a window started over is logged. A docked pose applies
only while `site/status` names the site of the active tags file (another site's pose never
applies, and until the site manager has handed over the tags file of a new site, nothing does).
The node never commands motion.

- **Fix.** Each settled window applies the docked pose as an explicit localization (source
  `dock`, sigmas `dock.sigma_xy` and `dock.sigma_yaw_deg`): always while `NONE`, and while
  localized when it moves the robot at most `dock.max_correction_m` and `dock.max_correction_deg`
  (or 3 sigma of the current estimate, when larger; `0`: no limit). Above `dock.warn_m` or
  `dock.warn_deg` it warns. A larger correction is refused, once per stay, with an error and a
  status message (another dock? a cable reported as charging?) that goes when the stay ends: a
  pose estimate, or `localization/reset` on the pile, localizes again. A pose carried over an
  odometry restart (source `carried_over`) is not verified (the robot may have been moved while
  the driver was down), so a settled rest re-anchors it however far, with the warning and its
  size. A pose estimate, `localization/start` or `assume_origin` while `charge_state` is
  `charging` holds until it is no longer `charging` (the robot left the pile), whatever the
  odometry does meanwhile.
- **Record.** The first time the robot rests on its pile localized at a site without a docked
  pose, the node asks `site/set_dock_pose` to store its pose, once per stay (`dock.auto_record`;
  again while `site/set_dock_pose` is not available yet, with a warning every 5 s).
  Only a pose that may become an anchor trusted at `dock.sigma_xy`: `LOCALIZED` with sigmas at
  most `dock.record_max_sigma_xy` and `dock.record_max_sigma_yaw_deg` (0.1 m, 3 deg), and not
  from the docked pose itself (`dock`: after `site/clear_dock_pose` it would come back) nor
  carried over (`carried_over`). Otherwise it warns once per stay with the reason; a pose
  estimate on the pile then records it in the same stay. `localization/record_dock_pose` records
  explicitly and overwrites the docked pose; it refuses with a reason without a site, away from
  the pile, while settling, while not localized or uncertain, and while localized from the
  docked pose itself (cleared or not) or a carried-over pose. A new docked pose ends the stay:
  the next settled window localizes from it.
- **Start.** With `assume_start_origin` the first odometry waits for the pile: for `site/status`
  and the tags file of its site without a deadline, for `charge_state` at most
  `dock.start_wait_sec`. A robot on or entering its pile is never late: while the word is
  `charging` (a publisher behind it) the start waits for a settled window, while it is `docking`
  or `error` (on the S10 also the dock without current) for `charging` or another word. Then,
  once:

| At start     | The site has a docked pose                    | None, a new site                                                   | None, but a frame (below)                        |
| ------------ | --------------------------------------------- | ------------------------------------------------------------------ | ------------------------------------------------ |
| on the pile  | localized from it (`dock`)                    | the map starts at the robot (`dock_origin`); `0, 0, 0` is recorded | `NONE` until a pose estimate or `assume_origin`  |
| off the pile | `NONE` until it docks or gets a pose estimate | map = odom (`origin`), as without `dock.enabled`                   | map = odom (`origin`), as without `dock.enabled` |

**Only a new site starts on the pile.** A site whose frame is already held by something in
`site/status` (a map or a mapping session, routes, surveyed tags, a charging point) but that has
no docked pose was set up elsewhere, at its start point: not every site has a charging pile, and
the pile the robot charges on is not its origin. Started resting on a pile there, the robot stays
`NONE`: map = odom would be no better, since odometry that starts with the stack (FAST-LIO on
the S10) starts on the pile too and would put the robot at the site's origin all the same. Its
warning and status say
`not localized: office has a map, 1 route but no docked pose, so the pile is not its origin: set a pose estimate, or assume_origin if the odometry started at its origin`.
A pose estimate or a tag (or `assume_origin`, when map = odom is the site's frame) localizes it,
and a rest on the pile then records as usual, the current one included. The pile itself is
always the driver's word: the robot rests on it only while `charge_state` is `charging` (and the
odometry is still), never for being still or lying down alone.

The map starting at the robot means `map → base_link` = identity, so `map → odom` is the inverse
of `odom → base_link`, not identity; its source is `dock_origin`, apart from `origin` (map =
odom), which may be a frame made up wherever the odometry started. Off the pile means another
word (`idle`, `undocking`, `line_charging`, one outside the Driver Contract), or no word or no
publisher by `dock.start_wait_sec`. An odometry restart before the start decided keeps the
decisions on the pile, but never takes map = odom from the new odometry: off the pile without a
docked pose it stays `NONE`, its status saying that the odometry restarted before the start
decided. Each fix bumps the localization epoch, so a `record_tags` running across it fails.

**Cable charging.** Only `charging` is the pile. Charging by cable is `line_charging` in the
[Driver Contract](../../../../docs/guide/Driver-Contract.md) (s10_ros2 reports it for the S10's
`Charge` 6): away from the pile, like `idle`. A driver that reports a cable as `charging` (s10_ros2
before `line_charging`) makes a robot on a cable look like one resting on its pile: not
localized, it takes the docked pose; at a site without one, a start on the cable puts the map
origin there and records the cable spot as the docked pose (a localized robot records it at its
first rest); localized within `dock.max_correction_m` of the docked pose, it is pulled onto it.
With such a driver, charge by cable only while Dharma is stopped or `dock.enabled` is false.

**Carry-over.** In mode `topic` an `odometry/restarted` after a silence of the odometry (a driver
restart) keeps the pose when the robot was localized and still before the silence (at most
`dock.carry_max_speed` and `dock.carry_max_turn_deg_s` over its last 0.5 s of odometry) and the
silence lasted from 0.5 s to `dock.carry_max_gap_sec` (`0`: off): `map → odom` becomes the last
`map → base_link` before the silence times the inverse of the first `odom → base_link` after
it, its covariance grown by `dock.carry_sigma_xy` and `dock.carry_sigma_yaw_deg`. The source is
`carried_over`, a warning is logged, the status says
`pose carried over an odometry restart (gap 3.2 s): dock to re-anchor`, and the next rest on
the pile re-anchors it.

- **The restart's own silence.** `odometry/restarted` comes with the first message of the new
  odometry, so the silence is the one still open (the node resets, waits for the first odometry,
  at most 5 s, and carries then) or one that ended at most 1 s before. An older silence (a link
  stall: both of its ends are the old odometry), a second silence within that second, or none (a
  jump) resets.
- **Not while the robot's charge task runs.** Not when the driver's `charge_state` was
  `docking`, `undocking` or `error` before the silence, or is at the restart: the robot's own
  program may move it while the driver is away.
- The poses are those of the odometry messages themselves, not TF's: a TF buffer that lags may
  still hold the old odometry when the new one has begun.

Otherwise the restart resets as before and the status names the reason, for example
`odometry restarted: localize again (not carried over: moving 0.62 m/s at the restart)`. A
restart of Dharma alone keeps nothing: the driver gives no odometry session to match yet.

### Namespace

Every topic and service name above is relative. In the root namespace they are `/map`,
`/initialpose`, `/localization/status` and so on. In a namespace the node hears and serves them
inside it: under `robot1` that is `/robot1/map`, `/robot1/initialpose` and
`/robot1/localization/...`, so two robots share none of them.
`leveling.imu_topic` and `scan_match.cloud_topic` resolve like any name: a relative value follows
the namespace, a value with a leading slash stays global.

`/tf` and `/tf_static` stay global on purpose (as everywhere in the stack, see `dharma_utils`):
all robots share one TF tree, so two robots need different frame names (`robot.frames.*`,
`lio_odom_frame`, `lio_body_frame`, `imu_frame`) and different tag frames in the site's tags
file.

RViz uses absolute names. A bringup that runs the stack in a namespace `<ns>` remaps them on
RViz, or gives it a configuration with the names of the namespace. For this node these are its
pose estimate, its tag markers and the map it matches scans against:

| RViz                  | Name in the RViz configuration | Remapped to                      |
| --------------------- | ------------------------------ | -------------------------------- |
| 2D Pose Estimate tool | `/initialpose`                 | `/<ns>/initialpose`              |
| tags display          | `/localization/tag_markers`    | `/<ns>/localization/tag_markers` |
| map display           | `/map`                         | `/<ns>/map`                      |

Two more things need care in a namespace:

- **Parameter files.** rcl matches the key of a parameter file against the full node name. A
  file keyed `localization_node:` does not reach `/<ns>/localization_node`, and nothing warns
  about it: rcl drops the values before the node sees them. Key `robot_params` and `params_file`
  with `/**` or `/**/localization_node`. The launch arguments (`sites_dir`, `tags_file`,
  `use_sim_time`) arrive in any namespace and win over every file. `config/localization.yaml` is
  keyed `/**/localization_node`, so its defaults reach the node in any namespace. Foxy matches
  only `/**` or the full name: there `dharma_utils.ros.launch.parameters` hands the node its own
  copy of each file keyed `/**`, so `robot_params` and `params_file` beat the defaults on Foxy
  as on Humble and Jazzy. One Foxy limit is left: a section keyed by the full name
  `/<ns>/localization_node` beats every `/**` section there, whatever the file order. A file
  that keys the node both `/**/localization_node` and `/<ns>/localization_node` therefore stops
  the launch on Foxy with an error.
- **FAST-LIO** publishes its cloud on the absolute name `/cloud_registered_body`, whatever its
  namespace. For scan matching in a namespace, remap that name on FAST-LIO to
  `/<ns>/cloud_registered_body`. With one robot only, a `scan_match.cloud_topic` with a leading
  slash (`/cloud_registered_body`) does the same without a remap.

<details>
<summary><b>Parameters</b></summary>

Frames and `base_height` come from the shared `robot.*` parameters of the product. Every
parameter has a description, a unit and a range: `ros2 param describe /localization_node <name>`.
The defaults are in `config/`; the code (`dharma_localization/core/config.py`) documents every
parameter.

| Parameter                                                | Default                                      |                                                         |
| -------------------------------------------------------- | -------------------------------------------- | ------------------------------------------------------- |
| `sites_dir`                                              | `~/dharma/map` (`dharma_utils.io.SITES_DIR`) | `load_tags` paths must resolve inside                   |
| `tags_file`                                              | `""`                                         | tags file at start (`~` and `$VAR` expanded)            |
| `robot.odometry.mode`                                    | `bridge`                                     | `bridge`, `tf` or `topic`, see [Node](#node)            |
| `robot.odometry.topic`                                   | `""`                                         | mode `topic`; empty: the driver's odometry              |
| `robot.odometry.rate_hz`                                 | `0`                                          | mode `topic`: stale after 5 periods; `0`: after 1 s     |
| `lio_odom_frame`, `lio_body_frame`, `imu_frame`          | `""`                                         | mode `bridge`: required; IMU turned into `imu_frame`    |
| `publish_hz`, `pose_hz`                                  | `20`, `10`                                   | `map → odom`, `localization/pose` (0: off, no routes)   |
| `assume_start_origin`                                    | `false`                                      | the odometry origin is the map origin at start          |
| `estimator.sigma_xy_per_sqrt_m`                          | `0.03`                                       | drift per metre travelled (not per second)              |
| `estimator.sigma_yaw_deg_per_sqrt_m`, `..._per_sqrt_rad` | `0.1`, `0.5`                                 | heading drift per metre and per radian turned           |
| `estimator.gate_confidence`                              | `0.99`                                       | chi-square gate of automatic corrections (3 dof)        |
| `estimator.max_sigma_xy`, `max_sigma_yaw_deg`            | `0.5`, `10`                                  | above: `UNCERTAIN`                                      |
| `tag.auto_localize`, `tag.auto_correct`                  | `true`, `true`                               | tags in view localize / correct through the gate        |
| `tag.max_distance_m`, `tag.max_view_angle_deg`           | `4.0`, `60`                                  | farther or more oblique detections are ignored          |
| `tag.sigma_xy_at_1m`, `tag.sigma_yaw_deg_at_1m`          | `0.02`, `1.0`                                | detection noise, growing with d² (position) and d (yaw) |
| `tag.record_duration_sec`, `record_min_samples`          | `2.0`, `5`                                   | `record_tags`; noisier recordings are refused           |
| `tag.record_wait_sec`                                    | `10.0`                                       | `record_tag`: the tag may take this long to show        |
| `leveling.enabled`, `leveling.imu_topic`                 | `true`, `""`                                 | gravity alignment of odom; empty topic: off (warning)   |
| `leveling.timeout_sec`                                   | `15`                                         | then the bridge goes up unleveled (warning)             |
| `scan_match.enabled`, `scan_match.cloud_topic`           | `false`, `""`                                | scan-to-map corrections; empty topic: off (error)       |
| `dock.enabled`, `dock.charge_state_topic`                | `false`, `charge_state`                      | [on the dock](#on-the-dock); the driver's word          |
| `dock.settle_sec`, `dock.still_m`, `dock.still_deg`      | `3.0`, `0.02`, `1.0`                         | charging and still this long: resting on the pile       |
| `dock.sigma_xy`, `dock.sigma_yaw_deg`                    | `0.02`, `1.0`                                | the docked pose as a measurement                        |
| `dock.warn_m`, `dock.warn_deg`                           | `0.1`, `3`                                   | a larger correction on the pile warns                   |
| `dock.max_correction_m`, `max_correction_deg`            | `3.0`, `45`                                  | larger and beyond 3 sigma: refused; `0`: no limit       |
| `dock.auto_record`, `dock.start_wait_sec`                | `true`, `15`                                 | record the first rest; the start waits this long        |
| `dock.record_max_sigma_xy`, `record_max_sigma_yaw_deg`   | `0.1`, `3.0`                                 | `auto_record` only below                                |
| `dock.carry_max_gap_sec`, `dock.carry_max_speed`         | `30`, `0.3`                                  | mode `topic`: [carry-over](#on-the-dock); `0`: off      |
| `dock.carry_max_turn_deg_s`                              | `15`                                         | not carried when turning faster at the restart          |
| `dock.carry_sigma_xy`, `dock.carry_sigma_yaw_deg`        | `0.1`, `3.0`                                 | added to a carried pose                                 |

The values a product most often overrides, with notes: [config/localization.yaml](config/localization.yaml).

</details>

## Estimator

An SE(2) Kalman filter over `map → odom` with a 3×3 covariance:

- **predict** adds noise per metre travelled and per radian turned by the odometry (counted in
  steps, so a robot standing still never grows uncertain);
- **update** takes a measurement of `map → base_link` with its covariance; the innovation is on
  `map → base_link`, so a fix far from the odometry origin is judged by how far it moves the
  robot, and a small rotation that would swing the robot metres away is rejected;
- automatic sources pass a **chi-square gate** on the innovation (Mahalanobis distance against
  `H P Hᵀ + R`): the gate opens as the uncertainty grows after a long drive, and stays tight right
  after a correction; the covariance update is in Joseph form;
- tag noise grows with distance and view angle, and a heading error moves the robot around the
  tag (lever arm), so far tags count little.

`auto_correct` uses the gate; `localization/start`, a pose estimate, `assume_origin` and a rest
on the charging pile are explicit and set `map → odom` directly. A far but consistent tag that
the gate rejects (after a kidnapping, a wrong 2D Pose Estimate) therefore still relocalizes
through `localization/start`.

A correction is published as the previous `map → odom` 1 ms before the new one, so tf2 never
interpolates a ramp across it: lookups before the correction see the old value, after it the new.

The Dharma console's menuconfig ([dharma_console](../../system/dharma_console))
lists these parameters, typed and checked (`console.py`, entry point `dharma.console`).

## Launch

```bash
ros2 launch dharma_localization localization.launch.py robot_params:=<robot.yaml>
ros2 service call /localization/load_tags dharma_interfaces/srv/LoadFile "{path: site/tags.json, create: true}"
ros2 service call /localization/start std_srvs/srv/Trigger
ros2 topic echo /localization/status
```

Arguments: `params_file`, `robot_params`, `use_sim_time`, `log_level`, `tags_file`, `sites_dir`.
Parameters are `[package defaults, robot_params, params_file, non-empty arguments]`: an empty
argument never overrides a params file. `use_sim_time` takes `true`, `1`, `yes`, `on` or `false`,
`0`, `no`, `off`; any other word stops the launch with an error, and so does a `robot_params` or
`params_file` that does not exist. The launch file builds this with `dharma_utils.ros.launch`
(`parameters`). In a namespace the key of a params file decides whether
it arrives, see [Namespace](#namespace). The node respawns (Humble and Jazzy; Foxy's launch
cannot respawn).

## Build

Needs [`dharma_utils`](../../core/dharma_utils) and
[`dharma_interfaces`](../../core/dharma_interfaces), in the same
workspace. Runs on ROS 2 Foxy (Python 3.8), Humble and Jazzy; on Foxy (Ubuntu 20.04) install
loguru with `pip3 install loguru`.

```bash
cd Dharma                          # the hub workspace: the stack is in src/dharma
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to dharma_localization
colcon test --packages-select dharma_localization
```

`test/unit` runs without ROS: `PYTHONPATH=$PWD python -m pytest test/unit`.

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one folder per part in the hub:
[utils](../../core/dharma_utils) ·
[interfaces](../../core/dharma_interfaces) ·
[odometry](../dharma_odometry) ·
**localization** ·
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

dharma_localization is released under the [Apache License 2.0](LICENSE).
