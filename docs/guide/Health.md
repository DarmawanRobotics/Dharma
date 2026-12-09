# Health

`dharma_health` turns the state of the robot into one typed signal. `health_monitor_node` runs
every check each second and publishes:

- `health/status` (`HealthStatus`, latched): `level` (`OK`, `WARN`, `ERROR`), `issues` (one line
  per problem, errors first) and `speed_scale` (0..1);
- `diagnostics` (`DiagnosticArray`): one status per checked item, `health: <item>`, for
  `rqt_robot_monitor`. Items stay listed when they recover.

```bash
ros2 topic echo /health/status
ros2 run rqt_robot_monitor rqt_robot_monitor
```

## Checks

| Item                   | WARN                                                                                   | ERROR                                                   |
| ---------------------- | -------------------------------------------------------------------------------------- | ------------------------------------------------------- |
| `sensor:<topic>`       | not published; slower than 80 % of its minimum rate; stamps too old or from the future |                                                         |
| `state:odometry`       | `INITIALIZING`, `DEGRADED`; no or stale status                                         | `LOST`                                                  |
| `state:localization`   | `NONE`, `UNCERTAIN`; no or stale status                                                |                                                         |
| `state:control`        | no or stale status                                                                     | e-stop engaged; field `BLIND`; field `STALE` (advisory) |
| `state:safety_scan`    | some sectors blocked; none received during the start-up grace                          | stale; blind (every sector blocked)                     |
| `node:/<ns>/<name>`    | not running yet (start-up grace); running twice                                        | not running                                             |
| `tf:<parent>-><child>` | late (cause clock, load or stopped), ahead of the clock, gone; a required edge missing |                                                         |
| `system:*`             | temperature, memory, disk, load, CPU, Jetson GPU over the limit; **unreadable**        |                                                         |
| `clock:ntp` (optional) | `chronyc tracking` offset above the limit, not synchronized, command failed            |                                                         |
| `odometry:unwatched`   | `robot.odometry.watch: false` and no odometry topic or `rate_hz` 0: nothing watched    |                                                         |

- **Stamps, not only rates.** Topics are subscribed raw and the header stamp is read from the
  serialized bytes (a point cloud is never deserialized). A 10 Hz topic with 2 s old stamps is
  late.
- **TF diagnosis.** Each dynamic edge keeps its ages over a window. Late but steady ages mean a
  clock offset of the source (`camera_init->body 1.8 s old, steady (source clock offset?)`),
  varying ages mean load, a stamp that stops advancing a stopped publisher. See
  [Troubleshooting](Troubleshooting.md).
- **Clock.** `clock:ntp` runs with `clock.enabled: true`, which the example
  `robots/example/stack.yaml` sets on the robot (dharma_sim's `config/stack.yaml` turns it off). It needs chrony:
  `scripts/setup.sh install timesync` (and `ptp` for the LiDAR), see
  [Time synchronisation](Troubleshooting.md#time-synchronisation).
- **Thermal zones** are read only when their type matches `system.thermal_zones` (CPU, GPU,
  junction, x86 package): some Jetson zones report bogus values.
- **Sensors from the robot file.** `robot.launch.py` watches what the robot file describes (see
  [Robot Profile](Robot-Profile.md#sensors-odometry-and-driver)): the LiDAR at half its `rate_hz`
  (`:0` appended for `stamp: arrival`, no stamp check), the estimator's odometry
  `robot.odometry.topic` (empty: the driver's `odom_topic`) at 0.8 of its `rate_hz`, each with a rule
  `sensor:<topic>=0.5`, and for `mode: bridge` the estimator's TF edge `<world_frame>-><body_frame>`
  in `tf.edges` (united with the edges of your files). One Mid-360 at 10 Hz and FAST-LIO give
  `/livox/lidar:5.0` and `/Odometry:8.0`. An entry of your stack file or `params_file` for the same
  topic (or rule pattern) wins; a file without `sensors.topics` watches only the described sensors,
  one without `degradation.rules` keeps `dharma_health`'s rules except its sensor rules.
  `sim.launch.py` keeps the lists of dharma_sim's `config/stack.yaml`.
- **The LiDAR through perception.** The bringup also sets `sensors.relays`
  `"<lidar topic>=perception/cloud_preview"`: health reads the LiDAR's rate and header stamps on
  the thinned copy lidar_sector_node publishes of every cloud it reads, and never takes the cloud
  itself (2.5 MB at 10 Hz on the S10). The finding keeps the LiDAR's name
  (`sensor:<lidar topic>`). A LiDAR topic without a publisher reads
  `<lidar topic> not published`, as before; without the preview it reads
  `<lidar topic> not seen: /perception/cloud_preview not published`; a published LiDAR whose
  clouds perception does not read (none sent, or a layout perception cannot read: see its log)
  reads `<lidar topic> 0.0 Hz on /perception/cloud_preview (min 5.0)`; a perception that falls
  behind reads only the newest cloud and shows as a slow LiDAR. `"<lidar topic>=<lidar topic>"`
  in `sensors.relays` of your stack file takes the cloud itself, as before.
- **Battery.** The bringup adds the driver's battery (`robot.driver.battery_topic`) to
  `sensors.topics`, `<topic>:0.5:0` (`/robot/battery` by default; none when the topic is empty):
  a driver that never publishes it, or below 0.4 Hz, is a warning `sensor:<topic>` at full speed
  instead of a silent low-battery handling that never fires. To change its rate, list the same
  topic in `sensors.topics` of your stack file; the bringup then keeps your entry.
- **Nodes** are named fully qualified (`/robot/control_mux_node`); the bringup adds every node it
  starts to `nodes.expected`.

### Unwatched odometry

With the rate at 0 or no odometry topic (`robot.odometry.topic`, else the driver's `odom_topic`)
health has no rate or staleness rule for the odometry. `robot.launch.py` therefore stops while an
estimator without a preset (`external`) leaves no odometry topic, `rate_hz` at 0 or, for
`mode: bridge`, `world_frame` or `body_frame` empty, naming them
([Robot Profile](Robot-Profile.md#unwatched-odometry)). A robot file that sets
`robot.odometry.watch: false` runs anyway. `odometry:unwatched` means the odometry is really
unwatched: health reports it only while `watch` is false and it has no odometry topic or the rate
is 0. Then it logs `robot.odometry.watch is false: the odometry runs unwatched (...)` at start and
reports a WARN for as long as it runs, so `health/status` never reads OK. An opt-out that still
gives a topic and a rate (or a preset method such as `fast_lio`, whose preset writes them) is
watched and reports nothing. The warning is advisory: it does not lower `speed_scale`. It is not an error because an error stops
the robot, and the opt-out is the owner's explicit decision to drive that way.

## Speed scale

`speed_scale` is the lowest scale any finding asks for: an error asks for 0, a warning for the
lowest matching `degradation.rules` entry or `degradation.warn_scale` (1). Advisory findings ask
for 1: `odometry:unwatched`, `sensor:none` and a protective field `STALE` on `state:control`.
The mux acts on a stale scan by itself at once (AUTO stops, REMOTE stops with `field.in_remote`
and creeps without it) and drives on with the next good scan, while a 0 from health would hold
the robot until the next health status, up to a second after a blip of one scan. A field `BLIND`
and the e-stop stay errors at 0: on a partly blind scan the mux lets AUTO drive away from the
sectors without data. The defaults halve the speed while the LiDAR or the estimator is slow or
late, or a TF edge is late:

```yaml
/**/health_monitor_node:
  ros__parameters:
    degradation:
      rules: ["sensor:/livox/lidar=0.5", "sensor:/Odometry=0.5", "tf:*=0.5"]
```

The control mux applies it with `use_health_limit: true`, to AUTO only unless
`health_in_remote: true`; a health status older than `health_timeout_sec` is ignored. Health is a diagnostic aid, not a safety function: the
protective field and the e-stop never depend on it.

## Configure

The bringup adds the described sensors; the robot sets what else to watch, e.g. in the
`stack.yaml` of its config folder:

```yaml
/**/health_monitor_node:
  ros__parameters:
    sensors:
      topics: ["/camera/color/camera_info:10.0:0.3"]
    tf:
      edges: ["camera_init->body"]
    clock:
      enabled: true
```

`topic:min_hz[:max_age_sec]` (max_age_sec 0: no stamp check). Do not list a camera image topic:
a raw subscription makes the driver encode every frame. Products add checks without forking: a
`Check` subclass registered in the `dharma_health.checks` entry point group and named in
`extra_checks`.
