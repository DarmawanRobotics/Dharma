<div align="center">

# dharma_health

**One typed health signal for the whole robot: sensor rates and stamp ages, TF edge ages, the
odometry, localization, control and safety-scan states, expected nodes and the computer, as a
`HealthStatus` with a speed scale and as diagnostics.**

[![CI](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Node](#node) · [Checks](#checks) · [Speed scale](#speed-scale) · [Parameters](#parameters) ·
[Launch](#launch) · [Build](#build)

</div>

---

## Node

`health_monitor_node` runs every check each `period_sec` (1 s) and publishes:

| Interface                | Type                                      |                                                                                                      |
| ------------------------ | ----------------------------------------- | ---------------------------------------------------------------------------------------------------- |
| `health/status`          | `dharma_interfaces/HealthStatus`, latched | `level` (`OK`, `WARN`, `ERROR`), `issues` (one line per problem, errors first), `speed_scale` (0..1) |
| `diagnostics`            | `diagnostic_msgs/DiagnosticArray`         | one status per checked item, `health: <item>`, with its values (`rqt_robot_monitor`)                 |
| `sensors.topics`         | any type, raw                             | rate and header stamp age (input)                                                                    |
| `sensors.relays`         | any type, raw                             | read instead of a watched topic: a light topic with its headers (input)                              |
| `odometry/status`        | `dharma_interfaces/OdometryStatus`        | input                                                                                                |
| `localization/status`    | `dharma_interfaces/LocalizationStatus`    | input                                                                                                |
| `control/status`         | `dharma_interfaces/ControlStatus`         | input                                                                                                |
| `perception/safety_scan` | `dharma_interfaces/SectorScan`            | input                                                                                                |
| TF                       |                                           | age of every dynamic edge, `robot.frames` odom → base (input)                                        |
| `odometry.topic`         | `nav_msgs/Odometry`                       | arrival age of one odometry topic, by default the driver's (input)                                   |
| `robot.driver` topics    | ROS graph                                 | the driver on `cmd_vel`, `odom`, `battery`, their types and QoS (input)                              |

The control mux scales every AUTO command by `speed_scale` with `use_health_limit: true`
(REMOTE too with `health_in_remote: true`; dharma_control). The node spins on rclpy's events executor where rclpy has one (Jazzy; Foxy and
Humble keep the single-threaded executor; `DHARMA_EVENTS_EXECUTOR=0` turns it off, see
dharma_utils).

## Checks

| Item (diagnostic name)                                       | WARN                                                                                                                                      | ERROR                                                                                         |
| ------------------------------------------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------- |
| `sensor:<topic>`                                             | not published (or its relay); below `rate_tolerance` × `min_hz`; stamps older than `max_age_sec` or ahead of the clock (clock offset)     |                                                                                               |
| `sensor:none`                                                | no watched topic has a `sensor:<topic>` rule below 1 (e.g. only the battery, or none): nothing lowers the speed (also logged at start-up) |                                                                                               |
| `state:odometry`                                             | `INITIALIZING`, `DEGRADED`; no or stale status                                                                                            | `LOST`                                                                                        |
| `odometry:<topic>`                                           | silent longer than `odometry.stale_warn_sec`; none received during the start-up grace                                                     | silent longer than `odometry.stale_error_sec`: the robot holds; none received after the grace |
| `state:localization`                                         | `NONE` (not localized), `UNCERTAIN`; no or stale status                                                                                   |                                                                                               |
| `state:control`                                              | no or stale status                                                                                                                        | e-stop engaged; field `BLIND`; field `STALE` (advisory: keeps the speed)                      |
| `state:safety_scan`                                          | some sectors blocked; none received during the start-up grace                                                                             | stale, blind (every sector blocked)                                                           |
| `node:<fully qualified name>`                                | not running yet (start-up grace); running twice                                                                                           | not running                                                                                   |
| `tf:<parent>-><child>`                                       | late (cause: `clock`, `load`), ahead of the clock; a required edge stopped, gone or missing                                               |                                                                                               |
| `tf:chain <odom>-><base>`                                    | no transform, or older than `tf.max_age_sec`                                                                                              |                                                                                               |
| `system:temperature`, `memory`, `disk`, `load`, `cpu`, `gpu` | above (disk: below) the limit; **unreadable** (never silently OK)                                                                         |                                                                                               |
| `driver:cmd_vel`, `driver:odom`, `driver:battery`            | during the start-up grace: what an error says                                                                                             | no driver on the topic, wrong type, incompatible QoS, invalid topic name                      |
| `clock:ntp` (optional)                                       | `chronyc tracking` offset above `max_offset_sec`, not synchronised, command failed                                                        |                                                                                               |

- **Stamps, not only rates.** Topics are subscribed raw: the header stamp is read from the
  serialized bytes, so a point cloud is never deserialised. A 10 Hz topic with 2 s old stamps
  is late; negative ages mean the source clock is ahead (clock offset).
- **Relays.** A heavy topic is read on a relay (`sensors.relays`, `"<topic>=<relay>"`): a light
  topic that repeats its messages' headers, such as dharma_perception's
  `perception/cloud_preview` for the LiDAR, so the node never takes the topic itself (the S10's
  cloud is 2.5 MB at 10 Hz). The finding keeps the topic's name (`sensor:<topic>`) and its stamp
  texts (`<topic> stamps 2.00 s old`), its diagnostic values name the relay (`via`). Whether the
  topic itself has a publisher is asked of the graph, without a subscription: without one it
  reads `<topic> not published`, as without a relay; a relay nobody publishes reads
  `<topic> not seen: <relay> not published`; a rate too low names the relay it was measured on,
  `<topic> 0.0 Hz on <relay> (min 5.0)`: the topic is published, its relay repeats too little of
  it (a LiDAR that sends nothing, or clouds perception cannot read). The rate and stamps are
  those of the relay: the clouds perception read, so a perception that falls behind (it reads
  only the newest cloud) shows as a slow LiDAR. A relay of a topic that `sensors.topics` does
  not list is ignored with a warning at start-up; `"<topic>=<topic>"` reads the topic itself.
- **TF diagnosis.** Each dynamic edge keeps its ages over `tf.window_sec`. Late but steady ages
  with fresh updates are a clock offset of the source, e.g. a LiDAR on its own clock:
  `camera_init->body 1.8 s old, steady (source clock offset?)`. Ages that vary or grow are
  late delivery (`system load?`); a stamp that stops advancing is a stopped publisher.
- **Required and optional edges.** A stopped publisher is a finding for the edges of `tf.edges`
  only. Any other edge may end, like a tag frame that leaves the camera view: it is dropped
  from the report and is watched again when it returns. The `odom->base` chain must stay
  fresh whatever its edges are called: a transform older than `tf.max_age_sec` is a warning.
- **Stale odometry.** The node watches one `nav_msgs/Odometry` topic: `odometry.topic`, else
  `robot.odometry.topic`, else the driver's `odom` from `robot.driver`. The hub's example
  robot (`robots/example`) sets neither of the first two, so there the check watches the driver's odometry
  (`/robot/odom`), not the estimator's `/Odometry`; set `odometry.topic` to watch another one.
  It measures the time since the last message arrived, not the header stamp, so a source on
  its own clock is not mistaken for a silent one. Silent longer than `odometry.stale_warn_sec`
  (0.5 s) is a warning; longer than `odometry.stale_error_sec` (2.0 s) is an error, so
  `speed_scale` is 0, AUTO stops and the robot holds. The next message clears it. Nothing
  received is a warning during the start-up grace and an error after it. Only in
  `robot.odometry.mode: topic` does localization also report `UNCERTAIN` when its odometry
  topic goes silent (`state:localization`); in modes `bridge` and `tf` it does not.
- **Clock.** `clock:ntp` is off by default; a robot turns it on with `clock.enabled: true` (the
  hub's `robots/example/stack.yaml` does, its `sim.yaml` does not). It needs chrony, which
  the hub's `scripts/setup.sh install timesync` installs, together with PTP for the LiDAR
  (`install ptp`): [time synchronisation](https://github.com/DarmawanRobotics/Dharma/blob/main/docs/guide/Troubleshooting.md#time-synchronisation).
- **Thermal zones** are read only when their type matches `system.thermal_zones` (CPU, GPU, Tj,
  x86 package): some Jetson zones report bogus values (PMIC-Die at 100 °C). Readings outside
  −40..150 °C are ignored.
- **Driver contract.** From `robot.driver` (namespace, `cmd_vel_topic`, `odom_topic`,
  `battery_topic`, `cmd_vel_type`) the node polls the ROS graph each period: a node must subscribe
  `cmd_vel` and publish `odom` and `battery`; every endpoint must use the expected type (`Twist`
  or `TwistStamped`, `nav_msgs/Odometry`, `sensor_msgs/BatteryState`); every publisher must
  serve every subscription (a reliable subscription to a best-effort publisher, or a transient
  local one to a volatile publisher, receives nothing). A missing driver names a topic with the
  same last segment if one exists: `no driver subscribes /robot/cmd_vel (found /cmd_vel)`. A
  topic the graph rejects, such as `cmd vel`, is reported as `cannot read <topic>: <reason>`
  and the other checks are still published. An empty topic is not checked. The check is off by
  default (`driver.enabled: true` turns it on) until the bringup takes the driver topics from
  `robot.driver`: with it on, `robot.driver.namespace` must match the namespace the driver
  really uses (today `ROBOT_NS`), and a robot without a battery topic needs
  `robot.driver.battery_topic: ''`, otherwise the robot stops after the start-up grace.
- A limit of 0 turns a system reading off. An empty state topic turns that check off.
- Products add checks without forking: a `Check` subclass registered as an entry point in the
  group `dharma_health.checks`, named in `extra_checks`.

## Speed scale

`speed_scale` is the lowest scale any finding asks for: an error asks for 0, a warning for the
lowest matching `degradation.rules` entry (`<issue name pattern>=<scale>`, fnmatch on the item
name) or `degradation.warn_scale` (1). The defaults halve the speed while a TF edge is late. No
sensor is watched by default. The Dharma bringup (dharma_bringup) derives `sensors.topics` and
the `sensor:<topic>=0.5` rules from the robot description: every LiDAR at half its `rate_hz`,
and the odometry at 0.8 of its `rate_hz` (not watched while `robot.odometry.rate_hz` is 0). It
reads the LiDAR on perception's `perception/cloud_preview` (`sensors.relays`
`"<lidar topic>=perception/cloud_preview"`). It also watches the driver battery
(`<battery_topic>:0.5:0`, no rule) unless the robot has none.
The example's `stack.yaml` (`robots/example`) lists none of these. When no watched topic would lower the
speed while late (no topic at all, or only topics without a `sensor:<topic>` rule below 1, such
as the driver battery), the node logs a warning at start-up and reports `sensor:none` as a
warning. That warning never lowers the speed: no `degradation.rules` entry (not even `sensor:*`
or `*`) and no `warn_scale` applies to it.

A protective field `STALE` in `control/status` (no fresh safety scan at the mux) is an error on
`state:control` (level, issue line and diagnostic stay ERROR) that does not lower `speed_scale`
either. The control mux acts on it by itself at once (AUTO stops, and so does REMOTE with
`field.in_remote`; REMOTE without it creeps at `field.remote_degraded_speed`) and drives normally
with the next good scan; a scale of 0 from health would hold the robot for up to a whole
`period_sec` after a blip of one scan, because the status is published once per period. A field
`BLIND` still asks for 0: on a scan with some sectors blocked the mux lets AUTO drive away from
them, and health's 0 holds the robot. The e-stop stays an error with scale 0, and a blind or
stale `perception/safety_scan` itself (`state:safety_scan`) still asks for 0.

A launch without the Dharma bringup sets the lists itself, for example:

```yaml
sensors:
  topics: ["/lidar/points:5.0", "/Odometry:8.0"]
  relays: ["/lidar/points=perception/cloud_preview"] # optional: the LiDAR thinned by perception
degradation:
  rules: ["sensor:/lidar/points=0.5", "sensor:/Odometry=0.5", "tf:*=0.5"]
```

## Parameters

Defaults in the dataclasses (`dharma_health/core/config.py`), the stack's values in
[config/health_params.yaml](config/health_params.yaml). All are validated on start and on
`ros2 param set`; the node also reads the shared `robot.*` profile (frames).

The Dharma console's menuconfig ([dharma_console](../dharma_console))
lists these parameters, typed and checked (`console.py`, entry point `dharma.console`).

<details>
<summary><b>health_monitor_node</b></summary>

| Parameter                               | Default                                                                              |                                                                                           |
| --------------------------------------- | ------------------------------------------------------------------------------------ | ----------------------------------------------------------------------------------------- |
| `period_sec`                            | `1.0`                                                                                | health/status and diagnostics period [s]                                                  |
| `startup_grace_sec`                     | `30.0`                                                                               | missing nodes and inputs only warn this long [s]                                          |
| `diagnostics_prefix`                    | `health`                                                                             | `<prefix>: <item>` in rqt_robot_monitor                                                   |
| `extra_checks`                          | `[]`                                                                                 | registered checks to add (entry points `dharma_health.checks`)                            |
| `sensors.topics`                        | `[]`                                                                                 | `topic:min_hz[:max_age_sec]` (max_age_sec 0: no stamp check)                              |
| `sensors.relays`                        | `[]`                                                                                 | `topic=relay`: rate and stamps of topic read from relay, a light copy                     |
| `sensors.rate_tolerance`                | `0.8`                                                                                | a rate below this share of min_hz is an issue                                             |
| `sensors.window_sec`                    | `5.0`                                                                                | rate window [s]                                                                           |
| `sensors.max_age_sec`                   | `0.5`                                                                                | stamp age limit of entries without one; 0: off [s]                                        |
| `sensors.max_future_sec`                | `0.1`                                                                                | stamps further ahead of the clock: clock offset [s]                                       |
| `sensors.discover_period_sec`           | `2.0`                                                                                | look for unsubscribed topics [s]                                                          |
| `system.thermal_zones`                  | `cpu*`, `gpu*`, `tj*`, `x86_pkg_temp`                                                | thermal zone types read (fnmatch, any case)                                               |
| `system.max_temp_c`                     | `85.0`                                                                               | hottest zone [°C]                                                                         |
| `system.max_memory_percent`             | `92.0`                                                                               | memory in use [%]                                                                         |
| `system.min_disk_free_gb`               | `5.0`                                                                                | free at `disk_path` [GB]                                                                  |
| `system.disk_path`                      | `~`                                                                                  | file system to watch (`~` and `$VAR` expanded)                                            |
| `system.max_load_per_cpu`               | `2.0`                                                                                | 1 min load average / CPUs                                                                 |
| `system.max_cpu_percent`                | `0.0`                                                                                | CPU busy share [%]                                                                        |
| `system.max_gpu_percent`                | `0.0`                                                                                | Jetson GPU load [%]                                                                       |
| `nodes.expected`                        | `[]`                                                                                 | `/namespace/name` of every node that must run                                             |
| `state.*_topic`                         | `odometry/status`, `localization/status`, `control/status`, `perception/safety_scan` | status inputs; empty: off                                                                 |
| `state.timeout_sec`                     | `3.0`                                                                                | a status older than this is stale [s]                                                     |
| `state.scan_timeout_sec`                | `1.0`                                                                                | a safety scan older than this is stale [s]                                                |
| `odometry.enabled`                      | `true`                                                                               | watch the odometry topic                                                                  |
| `odometry.topic`                        | `''`                                                                                 | `nav_msgs/Odometry` to watch; empty: `robot.odometry.topic`, else the `robot.driver` odom |
| `odometry.stale_warn_sec`               | `0.5`                                                                                | silent longer than this: warning [s]                                                      |
| `odometry.stale_error_sec`              | `2.0`                                                                                | silent longer than this: error, the robot holds [s]                                       |
| `tf.enabled`                            | `true`                                                                               | listen to TF                                                                              |
| `tf.edges`                              | `[]`                                                                                 | `parent->child` dynamic edges that must stay published (others may end)                   |
| `tf.max_age_sec`                        | `0.5`                                                                                | newest transform age [s]                                                                  |
| `tf.max_future_sec`                     | `0.1`                                                                                | stamps further ahead of the clock: clock offset [s]                                       |
| `tf.window_sec`                         | `5.0`                                                                                | age history per edge [s]                                                                  |
| `tf.offset_jitter_sec`                  | `0.2`                                                                                | late ages steadier than this: a clock offset [s]                                          |
| `clock.enabled`                         | `false`                                                                              | run `clock.command` (chrony)                                                              |
| `clock.command`                         | `chronyc tracking`                                                                   | prints `System time : x seconds fast/slow`                                                |
| `clock.period_sec`, `clock.timeout_sec` | `10.0`, `1.0`                                                                        | [s]                                                                                       |
| `clock.max_offset_sec`                  | `0.05`                                                                               | \|offset\| limit [s]                                                                      |
| `driver.enabled`                        | `false`                                                                              | check the `robot.driver` topics: driver present, type, QoS                                |
| `degradation.rules`                     | see [above](#speed-scale)                                                            | `<issue name pattern>=<scale>` for warnings; the lowest match wins                        |
| `degradation.warn_scale`                | `1.0`                                                                                | scale of warnings without a rule                                                          |

</details>

## Launch

```bash
ros2 launch dharma_health health.launch.py robot_params:=<robot.yaml> params_file:=<health.yaml>
ros2 topic echo /health/status
```

Parameters are applied as `[config/health_params.yaml, robot_params, params_file,
{non-empty arguments}]`; an empty argument never overrides a file, and a file argument that is set
but does not exist fails the launch. Arguments: `params_file`, `robot_params`, `use_sim_time`,
`log_level` (`info`). `use_sim_time` takes `true` / `1` / `yes` / `on` or `false` / `0` / `no` /
`off` (any case); another word fails the launch. A `~` in a file argument is the home folder. The
node respawns (Humble and Jazzy; Foxy's launch cannot respawn).

The defaults key the node's section `/**/health_monitor_node`, so the launch file works inside a
`PushRosNamespace` group: the node then runs as `/<namespace>/health_monitor_node` and still reads
them. Foxy matches only `/**` and a node's full name, so there the launch file passes a copy of the
defaults in which the section is named `/<namespace>/health_monitor_node`. On Foxy, entries under
a node's name win over `/**` entries whatever the file order: to change a value of
`config/health_params.yaml` in `params_file`, write it under `health_monitor_node` at the root
and under `/<namespace>/health_monitor_node` in a namespace; Humble and Jazzy also accept
`/**/health_monitor_node`. The launch arguments still win over such a section.

## Build

Needs [`dharma_utils`](../../core/dharma_utils) and
[`dharma_interfaces`](../../core/dharma_interfaces), in the same
workspace.

```bash
cd Dharma                          # the hub workspace: the stack is in src/dharma
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to dharma_health
colcon test --packages-select dharma_health
```

Code: `dharma_health/core/` is pure Python (one `Check` per family in `core/checks/`, the report
in `core/report.py`), the node is a thin `DharmaNode` wrapper.

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one folder per part in the hub:
[utils](../../core/dharma_utils) ·
[interfaces](../../core/dharma_interfaces) ·
[odometry](../../estimation/dharma_odometry) ·
[localization](../../estimation/dharma_localization) ·
[perception](../../perception/dharma_perception) ·
[mapping](../../estimation/dharma_mapping) ·
[navigation](../../navigation/dharma_navigation) ·
[control](../../navigation/dharma_control) ·
[neupan](../../navigation/dharma_neupan) ·
**health** ·
[console](../dharma_console) ·
[bringup](../dharma_bringup) ·
[bridge](../dharma_bridge) ·
[rviz](../../tools/dharma_rviz) ·
[sim](../../tools/dharma_sim).

A robot runs a Dharma release (a checkout of a hub tag) with its own config folder
and passes its robot and site values in its own parameter files, on top of the package defaults
in `config/`. Releases follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_health is released under the [Apache License 2.0](LICENSE).
