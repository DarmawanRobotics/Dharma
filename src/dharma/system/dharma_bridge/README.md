<div align="center">

# dharma_bridge

**The robot side of the handheld teleop protocol v2: sealed UDP sessions with the
DharmaController app, as one remote source of the control mux.**

[![CI](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Node](#node) · [Session](#session) · [Ingress](#ingress) · [Streams](#streams) ·
[Driving](#driving) · [REMOTE avoidance](#remote-obstacle-avoidance) · [Navigation](#navigation) ·
[Routes](#routes) · [Localization](#localization) · [Tags](#tags) ·
[Robot commands](#robot-commands) · [Charging](#charging) · [E-stop](#e-stop) ·
[Security](#security) · [Parameters](#parameters) · [Launch](#launch) · [Build](#build)

</div>

---

## Node

`bridge_node` serves one handheld (the DharmaController app) over UDP with the teleop protocol
v2: sealed sessions keyed by a shared key and a password. It reads the stack's status topics and
sends the robot state to the live session at `telemetry.state_hz` (10 Hz), and camera frames and
the lidar scan while the session wants them ([Streams](#streams)).

| Interface                                                   | Type                                       |                                                       |
| ----------------------------------------------------------- | ------------------------------------------ | ----------------------------------------------------- |
| UDP `link.port`                                             | protocol v2 APDUs, discovery JSON          | one socket, read as datagrams arrive (ingress thread) |
| `control/status`                                            | `dharma_interfaces/ControlStatus`, latched | mode, sources, e-stop, armed, field (input)           |
| `navigation/status`                                         | `dharma_interfaces/NavigationStatus`       | `nav`, `nav_msg`, `dock_patrol` (input)               |
| `localization/status`                                       | `dharma_interfaces/LocalizationStatus`     | `localization` (input)                                |
| `health/status`                                             | `dharma_interfaces/HealthStatus`           | `health.ok`, `health.issues` (input)                  |
| `odometry/trip`                                             | `dharma_interfaces/TripStatus`             | `trip` (input)                                        |
| `battery`                                                   | `sensor_msgs/BatteryState`                 | `battery` (input, percent = `percentage` x 100)       |
| `cmd_vel`                                                   | `geometry_msgs/Twist`                      | `cmd`, the mux output (input)                         |
| TF                                                          | `robot.frames.map` -> `robot.frames.base`  | `pose`, `mark_dock` (input)                           |
| `control/remote/<drive.source>/cmd_vel`                     | `geometry_msgs/Twist`                      | sticks and zeros (output)                             |
| `control/estop_request`                                     | `std_msgs/String`                          | reason `<drive.source>` on `estop` (output)           |
| `control/estop/engage`                                      | `std_srvs/Trigger`                         | when the request is not confirmed in 0.2 s (client)   |
| `control/estop/release`                                     | `std_srvs/Trigger`                         | `estop_release`, own e-stop only (client)             |
| `control/set_mode`                                          | `dharma_interfaces/SetMode`                | `set_mode` (client)                                   |
| `<commands.mux_node>/get_parameters`, `set_parameters`      | `rcl_interfaces`                           | `remote_avoidance`, `field_size`: `field.*` (client)  |
| `localization_node/get_parameters`, `set_parameters`        | `rcl_interfaces`                           | `tag_localization`: `tag.auto_*` (client)             |
| `navigation/start`, `stop`, `pause`, `resume`               | `std_srvs/Trigger`                         | `nav_*`; `pause` also before entering REMOTE (client) |
| `<commands.follower_node>/get_parameters`, `set_parameters` | `rcl_interfaces`                           | `speed` and `nav_speed`, `speed.cruise` only (client) |
| `<commands.follower_node>/set_parameters`                   | `rcl_interfaces`                           | `set_controller`, `controller` only (client)          |
| `navigation/controller`                                     | `std_msgs/String` (JSON), latched          | `controller`, its status, `path_shift` (input)        |
| `navigation/controller_plan`                                | `nav_msgs/Path`, map frame                 | the plan stream `M_NP_NA_1` (input)                   |
| `site/status`                                               | `dharma_interfaces/SiteStatus`, latched    | active site: routes, `site`, `mapping`, dock (input)  |
| `navigation/waypoints`                                      | `dharma_interfaces/WaypointPath`, latched  | the route stream, `dock_patrol`'s route (input)       |
| `navigation/set_path`                                       | `dharma_interfaces/SetPath`                | `dock_patrol`: the loaded route again (client)        |
| `mapping/status`                                            | `dharma_interfaces/MappingStatus`, latched | `mapping` of the site being mapped (input)            |
| `site/load`                                                 | `dharma_interfaces/LoadSite`               | `load_site` (client)                                  |
| `localization/assume_origin`                                | `std_srvs/Trigger`                         | `load_site` with `origin` (client)                    |
| `mapping/start`                                             | `dharma_interfaces/StartMapping`           | `mapping_start` (client)                              |
| `mapping/save`, `mapping/stop`                              | `std_srvs/Trigger`                         | `mapping_save`, `mapping_stop` (client)               |
| `route/saved`                                               | `std_msgs/String`                          | ends `recording` (input)                              |
| `route/start`, `route/stop`                                 | `std_srvs/Trigger`                         | `record_start`, `record_stop` (client)                |
| `route/mark_stop_point`                                     | `dharma_interfaces/MarkStopPoint`          | `mark_stop` (client)                                  |
| `navigation/load_path`                                      | `dharma_interfaces/LoadPath`               | `load_route` (client)                                 |
| `localization/start`, `localization/record_tags`            | `std_srvs/Trigger`                         | `localize`, `record_tags` (client)                    |
| `site/tags`                                                 | `dharma_interfaces/SiteTags`, latched      | `tags`, the active site's tags (input)                |
| `site/declare_tag`, `site/edit_tag`, `site/delete_tag`      | `dharma_interfaces/SetTag`                 | `record_tag`, `edit_tag`, `delete_tag` (client)       |
| `localization/record_tag`                                   | `dharma_interfaces/RecordTag`              | `record_tag` (client)                                 |
| `odometry/trip_reset`                                       | `std_srvs/Trigger`                         | `trip_reset` (client)                                 |
| `localization/record_dock_pose`, `site/clear_dock_pose`     | `std_srvs/Trigger`                         | `record_dock_pose`, `clear_dock_pose` (client)        |
| `<robot.driver.namespace>/<name>`                           | `std_srvs/Trigger`                         | `robot_command`, listed names only (client)           |
| `<robot.driver.namespace>/<drive.charge_state_topic>`       | `std_msgs/String`, latched                 | `charge`, the robot's own charge task (input)         |
| `docking/status`                                            | `dharma_interfaces/DockingStatus`, latched | `docking`; offers the docking commands (input)        |
| `docking/dock`, `docking/undock`, `docking/cancel`          | `std_srvs/Trigger`                         | the docking commands, `dock_patrol` (client)          |
| `site/set_charging_point`                                   | `dharma_interfaces/SetChargingPoint`       | `mark_dock` (client)                                  |
| `<lidar.topic>`, default `perception/cloud_preview`         | `sensor_msgs/PointCloud2`                  | lidar scan, while the session wants it (input)        |
| TF                                                          | `robot.frames.base` -> the cloud's frame   | the lidar's mount, static (input)                     |
| `lidar_map.topic`, default `/cloud_registered`              | `sensor_msgs/PointCloud2`                  | the lidar map's clouds, while wanted (input)          |
| `odometry/restarted`                                        | `std_msgs/Empty`                           | clears the lidar map (input)                          |
| TF                                                          | `odom` -> the cloud, `map` -> `odom`       | the lidar map: built in odom, sent in map (input)     |
| `field_view.topic`, default `control/field_view`            | `std_msgs/String`, JSON                    | control_mux_node's field view, while wanted (input)   |
| `telemetry.body_height_topic`, default none                 | `std_msgs/Float32`                         | `body_height` in the state (input)                    |
| `side_camera.status_topic`, default none                    | `std_msgs/String`, JSON                    | `side_camera` in the state (input)                    |
| `side_camera.obstacles_topic`, default none                 | `sensor_msgs/PointCloud2`                  | the `side_camera` layer, while wanted (input)         |
| `ffmpeg`, a child process                                   | RTSP of `video.host` -> JPEG               | camera frames, while the session wants them           |
| `/proc/stat`, `/proc/meminfo`, thermal zones, GPU devfreq   | read every `telemetry.load_period_sec`     | the computer's load in `health`, in a session (input) |

State fields the app reads: `seq`, `pose`, `mode`, `estop`, `field`, `nav`, `nav_msg`,
`localization`, `battery`, `cmd`, `health`, `speed`, `trip`, `recording`, `docking` (while
docking_node reports, [Docking](#docking)). Added for a later app: `remote_source`, `armed`,
`estop_reasons`, `docking_source`, `control`, `charge`, `loc_msg` (localization's message,
[Sites](#sites)), `dock_patrol` (once a dock patrol ran, [Dock patrol](#dock-patrol)), `layers`
([Streams](#streams)), `tags` (the active site's tags, on a change and once a second,
[Tags](#tags)), `tags_seen` (the names of the tags in view, [Tags](#tags)), `body_height` and
`side_camera` (with their topics set, [Streams](#streams)).

- `control` is `ok`, `stale` (older than `drive.status_timeout_sec`; the other fields keep the
  last values) or `unknown` (no `control/status` yet). While it is `unknown`, `mode` is `auto`,
  `estop` and `armed` are false, `estop_reasons` is empty and `field` is `stale`: these are
  placeholders, not a report that the robot is not e-stopped.

- `mode` is `remote` only while the mux reports REMOTE with this bridge's `drive.source`;
  another source driving is shown as `auto` with its name in `remote_source`.
- `docking_source` names the docking source while docking drives the robot in AUTO (empty
  otherwise), as `control/status` reports it.
- A blind protective field is sent as `stale`: the app has no word for it and would show an
  unknown word as "off".
- `charge` is the driver's `charge_state` (`idle`, `docking`, `charging`, `line_charging`,
  `undocking`, `error`), only with `drive.charge_state_topic` set and once the driver published
  it. While it is not `idle`, `field` is `off` ([Charging](#charging)).
- `health.issues` starts with the bridge's own problems: `no control status`, or
  `control status stale` when `control/status` is older than `drive.status_timeout_sec`.
- `speed` is `{target, min, max}`: the follower's `speed.cruise`, the larger of its
  `speed.min_speed` and `speed.approach_speed`, and `robot.limits.max_vx`. It is read from
  `commands.follower_node` once a second and left out while the follower does not answer.
- `health` also carries the robot computer's load, under the keys DharmaController's
  `SystemLoad` reads, each rounded to 0.1: `cpu` (% busy of all cores since the previous read,
  iowait counted idle), `ram` (% used: `MemTotal` - `MemAvailable` of `/proc/meminfo`),
  `ram_used` and `ram_total` (GB, counted as GiB like dharma_health), `temp` (°C, the hottest
  thermal zone whose type matches `telemetry.load_thermal_zones`; below -40 or above 150 is a
  sensor fault and left out) and `gpu` (% busy: the `NN` of a `/sys/class/devfreq/*gpu*/load`
  that reads `NN@<freq>Hz`, as the Mali of an RK3588 does). The bridge reads them itself every
  `telemetry.load_period_sec` (1 s) while a session is live, from files it opens once at start
  and reads again from their start (about 0.5 ms on the S10 Pro's RK3588). A figure that cannot
  be read is left out, never sent as NaN: `cpu` until the second read of a session (or after a
  change of the period), `gpu` without such a GPU, all of them while
  `telemetry.load_period_sec` is 0. A file that appears after the start is not read.
- The thermal zones of `temp` are chosen by their type once at start, and `bridge ready` names
  them (`thermal_zones`). The default types are the computer's own sensors: CPU, GPU, Tj and
  the x86 package as in `system.thermal_zones` of dharma_health, and the RK3588's `soc`,
  `bigcore0`, `bigcore1`, `littlecore`, `center`, `gpu` and `npu` (all seven on the S10 Pro).
  Other zones are left out: a Jetson's PMIC-Die reads 100 °C whatever the heat, and a device's
  zone such as a Wi-Fi card's (`iwlwifi*`) is not the computer's and slow to read (on an Intel
  PC a read takes 2.7 ms with it, 0.5 ms without).
- Not reported yet: `mission`.

## Session

- **Handshake.** `Noise_NNpsk0_25519_ChaChaPoly_SHA256` with the shared key; another key or
  protocol version is rejected. A handshake only makes a waiting channel (at most 8, 10 s each).
- **Session open.** A waiting channel becomes the live session when its session open carries
  the password (compared in constant time); a wrong password is answered `denied`. Another IP
  address is answered `busy` while the driver was heard in the last 3 s; the same IP address (an
  app restart) replaces its session. The welcome lists the commands the bridge offers
  (`commands`), the robot's own commands (`robot_commands`, from `commands.robot_commands`), the
  robot's speed limits, its cameras (`cameras`), the path controllers (`controllers`,
  `controller`, as in the state, [Navigation](#navigation)) and, with `video.host` set, where the
  app plays them over WebRTC (`video`). A new session then gets the loaded route. The session open's
  `streams` and later stream selections choose the camera frames and the lidar scan
  ([Streams](#streams)).
- **Keep-alive.** The live session ends after `link.session_timeout_sec` (3 s) without an
  authentic APDU, on a STOPDT act, or when the node stops (it sends a STOPDT act first).
- **Test.** A test ASDU is echoed with the handheld's time.
- **Commands.** Answered once per id and cached for the session (200 answers); a repeat of a
  running command is answered "running" again and never runs it twice. An unknown command fails
  with `unknown command`, and a command whose code raises fails with `internal error` (the
  error goes to the log). Every command except `estop` (and `robot_command` `emergency_stop`) is
  refused while `control/status` is missing or stale. Offered today: `estop`, `estop_release`,
  `set_mode`, `remote_avoidance`, `field_size`, `tag_localization`, `features` while one of its
  features is available, `nav_start`, `nav_stop`, `nav_pause`, `nav_resume`,
  `nav_speed`, `set_controller`, `record_start`, `record_stop`, `mark_stop`, `list_routes`, `route_info`,
  `load_route`, `get_route`, `delete_route`, `rename_route`, `localize`, `record_tags`,
  `record_tag`, `edit_tag`, `delete_tag`, `trip_reset` while the trip meter publishes
  `odometry/trip`, `record_dock_pose` and `clear_dock_pose` while localization offers
  `localization/record_dock_pose`, `robot_command` while `commands.robot_commands` lists a name,
  and `mark_dock`, `dock_start`, `dock_stop`, `dock_cancel`, `dock_patrol` once docking_node has
  published `docking/status`.
- **Discovery.** `{"t":"discover"}` is answered with a clear-text beacon (name, model, battery,
  mode, who drives; `auto` while `control/status` is missing or stale) while `link.discovery`
  is true. A v1 `hello` is answered with the v1 `denied`, at most once per second per address.
  The bridge speaks v2 only.
- Station: ASDUs for another common address than `link.station_address` (or `0xFFFF`) are
  dropped and do not keep the session alive.

## Ingress

A thread waits on the socket and reads what has arrived as one batch, with the kernel's receive
time of each datagram. It handles at once, in this order: every `estop`, the newest joystick
ASDU of the batch (the older ones are dropped, as the counter rule would drop them), and the
test ASDUs; then it sends their answers. Everything else (session open and end, the other
commands, stream selections, discovery) goes to the executor, in arrival order. From a session
change or an `estop_release` on, everything waits its turn in that order, so neither a release
nor the end of a session can undo a newer STOP. The thread never creates a ROS entity or calls a
service; the executor does. So the driver's `emergency_stop` (a listed `robot_command`) waits its
turn there, and so does `estop` while the robot's own charge task runs, when it calls that
service too ([Charging](#charging)). Everything after them waits as well, so no stick goes out
before their hold.

A 10 ms timer keeps the session timeouts, the single zero after the sticks stop and the running
commands. It also reads the socket, as before the thread, with `link.ingress_thread: false` or
after the thread failed (logged as an error). One lock guards the session. The state, the camera
frames, the lidar scan and the route are built outside it and sent one datagram per hold;
`list_routes` and `route_info` read the files and fit their answer outside it too (a session
that replaced the asking one meanwhile gets neither the answer nor the rest of the route).
`delete_route` and `rename_route` keep it: their checks and the move are a few file-system calls
that must see one state. A loop that lets the lock go between two holds (the segments of a
frame, the executor's share of a batch) waits until a waiting ingress thread has it: Python's
lock would let the loop take it again first. While the thread runs, Python switches threads
every 0.5 ms instead of every 5 ms (the GIL switch interval), so the thread runs soon after a
datagram; with `link.ingress_thread: false` the interval stays Python's.

While datagrams arrive the bridge logs every 10 s how fast it was, and 1 s after each STOP what
that STOP took:

```text
ingress n=<n> recv_to_publish_us p50=<n> p99=<n> max=<n> joy_gap_ms p50=<x> p95=<x> max=<x> pauses=<n> batch_max=<n> lock_wait_us p99=<n>
estop id=<id> recv_ns=<n> recv_to_request_us=<n> copies=<n>
```

`recv_to_publish_us` runs from a stick's kernel receive time to its publication, `joy_gap_ms`
is the time between sticks; a silence longer than `drive.joy_timeout_sec` counts as one of the
`pauses` instead (the sticks stopped: a STOP, AUTO, a new session, or a stall). `lock_wait_us`
is the thread's wait for the lock. `recv_ns` is the kernel receive time of the STOP's first copy
(`CLOCK_REALTIME`, as `tcpdump -tt` shows it), `recv_to_request_us` the time until
`control/estop_request` was published, `copies` the copies of its id that came within that
second.

## Streams

The app plays the cameras over WebRTC straight from MediaMTX: the bridge only tells it where
(`video` in the welcome) and never touches that video. In the session the bridge sends two
streams of its own, each only while the live session wants it:

- **Camera frames** (`M_CF_NA_1`), the app's fallback while WebRTC does not play: JPEGs of one
  camera at the session's `camera_fps`, from 0.5 to `video.jpeg_max_fps`. While the session wants
  `camera`, the bridge runs one `ffmpeg` for that camera, reading
  `rtsp://<video.host>:<video.rtsp_port>/<path>` and writing JPEGs `video.jpeg_width` wide.
  For a fallback view it decodes cheaply (`-skip_loop_filter all -flags2 fast`: no deblocking
  filter, the decoder's shortcuts) and scales with `fast_bilinear`: 42 % instead of 51 % of an
  A55 core per stream on the S10 Pro, for slightly blockier frames. Another camera or rate
  restarts it; no camera or no session stops it (SIGTERM, SIGKILL after
  2 s). A failing `ffmpeg` (missing, refused, ended, no frame for 10 s) starts again after 1 s,
  doubling up to 30 s. The log tells when the camera starts, streams, fails and stops, not every
  retry, and never with the credentials.
- **Lidar scan** (`M_LS_NA_1`): at most `lidar.max_points` points of the newest cloud on
  `lidar.topic`, spread evenly over it and within `lidar.range_m` of the lidar, as int16 x, y, z
  in centimetres in `robot.frames.base`, at most `lidar.hz` times a second. Points inside
  `robot.footprint` grown by `lidar.self_margin` are the robot itself (wheels, legs, LiDAR guards)
  and left out, as perception's self filter does. The bridge subscribes
  only while the session wants `lidar`. A cloud in another frame waits for the static TF of the
  lidar's mount (a warning every 5 s). By default `lidar.topic` is dharma_perception's
  `perception/cloud_preview`: every cloud lidar_sector_node reads, thinned to perception's
  `preview.max_points` (4000) points spread evenly over the scan, in the LiDAR's frame. The app
  draws the same scan as from the LiDAR topic (the same frame, self filter and range, and
  `lidar.max_points` points as long as that is at most `preview.max_points`: a scan never has
  more points than the preview, so raise both together), from any LiDAR perception reads (Livox
  and LaserScan too), and the bridge never takes the whole cloud. `lidar.topic` naming the LiDAR
  itself still works; empty: no lidar scans.
- **Lidar map** (`M_LM_NA_1`, type 5): the surroundings as a map under the live scan, from the
  odometry's registered clouds. The bridge subscribes `lidar_map.topic` while the session wants
  `map`; empty, it is FAST-LIO's `/cloud_registered` when `robot.odometry.method` is `fast_lio`
  (its scan in `camera_init` after its voxel filter, a few thousand points at 10 Hz), and no
  map otherwise (`method: external`: the welcome's `layers` has no `map`, the state says
  `unavailable`). At most `lidar_map.integrate_hz` (1) times a second the newest cloud is moved
  into `odom` (TF `odom` <- the cloud's frame), the points between `lidar_map.min_height_m`
  (0.1) and `lidar_map.max_height_m` (2.0) above the floor under the robot (`odom` z of
  `robot.frames.base` minus `robot.base_height`; the floor and the ceiling are left out) are
  added as voxels of `lidar_map.voxel_m` (0.25 m), and only the voxels within
  `lidar_map.radius_m` (40 m) of the robot are kept, the nearest `lidar_map.max_points` (12000)
  of them. Every `lidar_map.period_sec` (2 s) the whole map is sent as the voxel centres, int16
  x, y, z in centimetres in `robot.frames.map` (the pose's frame), `map` <- `odom` taken then:
  a new `map -> odom` (localization, a dock) moves the map with the pose and never tears it. An
  unchanged map under the same `map -> odom` is sent again every fifth period only. Each frame
  is the whole map: the app replaces the one it shows; an empty frame clears it.
  `odometry/restarted` clears the map (its `odom` frame is a new one). Points beyond 327 m of
  the map origin are not sent. Without `map -> odom` (not localized) no map is sent.
- **Field view** (`M_FV_NA_1`, type 6): the protective field as control_mux_node uses it now,
  its zones and the points that limit it, as the JSON control_mux_node publishes on
  `field_view.topic` (`control/field_view`, 2 Hz, built only while someone subscribes; the
  bridge subscribes while the session wants `field`). The bridge forwards it as it is (up to
  64 KB): an object with `t` `"field"`, `state`, `speed`, `heading`, `stop`, `limited`,
  `stop_zone`, `limited_zone`, `points`, `blind`, `sector` and `settings` (the sizes in use,
  [Protective field size](#protective-field-size)), in `robot.frames.base` and
  metres ([dharma_control](../../navigation/dharma_control/README.md#field-view)).
- **Side camera** (`M_SC_NA_1`, type 8, its own stream, segments as the field view): the obstacles the side-camera node
  sees beside the body (shadow mode: it never slows or stops the robot), from
  `side_camera.obstacles_topic` (`sensor_msgs/PointCloud2` in `robot.frames.base`, fields x, y,
  z, near; subscribed while the session wants `side_camera`). At most 2 a second the bridge sends
  `{"layer": "side_camera", "points": [[x, y], ...], "near": [bool, ...]}`: at most 200 points
  spread evenly, in metres rounded to 0.01; `near` marks an obstacle somewhere between the body
  and its point. An empty cloud goes as an empty frame. A cloud in another frame is not sent.
- `layers` in the welcome lists what a stream selection may want besides the cameras: `lidar`
  (with `lidar.topic`), `map` (with a registered cloud), `field` (with `field_view.topic`) and
  `side_camera` (with `side_camera.obstacles_topic`; without it the state's `layers` has no
  `side_camera` either).
  The state's `layers` says what each one does now, `lidar`, `map` and `field` each an object
  with `state` (the map also `points`, `voxel` and, while waiting, `reason`): `off` (not
  wanted), `ok` (sent lately), `waiting` (wanted, nothing to send yet; for the map with a
  `reason`: no cloud yet, a missing TF, not localized) or `unavailable` (this robot has no
  such layer; the map says why). The app's brief:
  [docs/briefs/lidar-map-field.md](../../../../docs/briefs/lidar-map-field.md).
- **Body height and side camera in the state.** Like `tags`, not in every state: a state without
  them leaves the app's value as it was. `body_height` (m, rounded to 0.001) is the newest
  `std_msgs/Float32` of `telemetry.body_height_topic` (the S10's `/s10/height`), once a second
  and at once when it moved by more than 0.01 m. `side_camera` is the side-camera node's status
  (`side_camera.status_topic`, its JSON at 1 Hz) as `{"state", "fps": [left, right],
  "obstacles", "mode": "shadow"}`, once a second and at once when `state` changes. `state` is
  the node's: `ok`, `degraded` (a camera below 1 fps or reconnecting), `down` (no frames),
  `off` (switched off) or `learning` (no floor learned yet); `obstacles` the obstacle sectors of
  all cameras. A status without a known `state` is ignored; none for 3 s (also none since the
  start) is `down`, with fps 0 and no obstacles. Without its topic neither field is sent.
- **Controller plan** (`M_NP_NA_1`, type 7): the poses the path controller plans to drive next
  (its horizon, e.g. 10-20 for NeuPAN), as float32 little-endian x, y pairs in metres in
  `robot.frames.map`, like `pose`; at most 200 pairs. The follower publishes
  `navigation/controller_plan` only for a controller that plans (`mppi`, an external one such
  as `neupan`), at most 10 times a second while a route runs; the bridge passes it on at most
  10 times a second to the live session, whatever it selected. An empty frame clears the line
  (the run ended or the controller holds without a plan), and always goes at once. Like every
  stream it is segmented and usable only whole; its segments are best effort (TOS `0x00`).
- A new session wants nothing until its session open's `streams` ask; a stream selection
  (`C_SS_NA_1`) changes what the session wants: `camera`, `lidar`, `video`, `map`, `field` and
  `side_camera` are booleans. Values of the wrong type are ignored, an unknown `camera_name` is
  the first camera and `camera_fps` is clamped to 0.5..`video.jpeg_max_fps`.

The welcome lists the cameras by id (`cameras`, in `video.cameras` order). With `video.host`
set, `video` gives the app MediaMTX's WebRTC (WHEP) address: `host`, `port`
(`video.webrtc_port`), `path` (the first camera's) and `paths` (camera id to MediaMTX path),
with `"auth": "none"` when MediaMTX reads without credentials, or `user` and `token` (the
password in `video.password_file`) when it needs them. Without `video.host` there is no camera
and no `video`.

The Lynx S10 Pro: MediaMTX on the motion host reads without credentials, and the lidar publishes
`/LIDAR/POINTS` (about 97 000 points, 2.5 MB, at 10 Hz), which lidar_sector_node thins into
`perception/cloud_preview` (the default `lidar.topic`). In the robot folder's `stack.yaml`:

```yaml
/**/bridge_node:
  ros__parameters:
    link.robot_kind: s10
    video.host: 10.21.33.103
    video.cameras: [front, rear, left, right]
    video.paths: [video4, video0, video2, video6]
```

CPU: WebRTC costs the robot computer nothing, the app reads MediaMTX on the camera host. While it
runs, `ffmpeg` decodes the camera's H.264 and encodes JPEGs, niced (10), on the CPUs the
bridge may use: lower `video.jpeg_max_fps` or `video.jpeg_width` where the CPU is short. A
bridge pinned to one core (`taskset`) would share it with `ffmpeg`: `video.ffmpeg_cpus` sets
`ffmpeg`'s CPUs instead (the S10 Pro: `[0, 1, 2, 3]`, the RK3588's A55 cores); a CPU the computer
does not have is logged at start. Pin the running bridge (`taskset -apc <cpus> <pid>`, every
thread), not its start: a `taskset` with a file capability (the S10 Pro's: `cap_sys_nice=ep`) runs
in secure-execution mode, its loader removes `LD_LIBRARY_PATH` from the environment, and a ROS
program started by `taskset -c <cpus> <command>` does not find its libraries. The bridge seals
and sends a camera frame one segment at a
time, so a STOP waits for one segment, not for the whole frame. A lidar scan
reads only the points it may keep (four candidates per point sent) from the cloud's buffer,
without copying it. While the bridge subscribes, rclpy still takes and converts every cloud,
10 times a second: `lidar.hz` limits the scans built and sent, not that cost. That is why the
default is the preview (4000 points, 48 KB a cloud): with the S10's 2.5 MB clouds the bridge
spent 3.9 to 4.3 % of a desktop core (Core Ultra 9 285K) while the app showed the lidar, with the
preview 0.5 to 0.7 % (measured with a synthetic cloud of the S10's size; the RK3588 is about
three times slower).

Wi-Fi and CPU of the layers on the S10 Pro (figures for the defaults): the live scan 1500
points x 6 B at 5 Hz, about 45 KB/s; the lidar map at most 12000 points x 6 B = 72 KB every
2 s while it changes, about 36 KB/s (every 10 s, 7 KB/s, while it does not); the field view
360 sectors at 2 Hz, at most 6 KB a view, about 11 KB/s: under 100 KB/s for all three. Adding a
cloud to a full map (12000 voxels, a 4000-point FAST-LIO cloud) takes 0.9 ms and building the
map frame 0.25 ms on a Core Ultra 9 285K, about 4 and 1 ms on an A55 core of the RK3588: under
0.5 % of one core at 1 Hz. rclpy still converts every registered cloud while the map is wanted
(4000 points of 48 B, about 190 KB, 10 times a second): about 1 % of an A55 core more, estimated
from the lidar scan's figures above. The field view costs control_mux_node 0.4 ms (desktop) per
view, only while someone listens.

## Driving

The bridge is one remote source of the control mux and nothing more: it publishes only
`control/remote/<drive.source>/cmd_vel`. The mux stays the only publisher of `cmd_vel`, with its
envelope, protective field, watchdog and e-stop latch.

- **`set_mode {mode: remote}`.** Refused while another remote source drives, unless that
  source is listed in `drive.preempt_sources`. The bridge calls `navigation/pause` first (when
  it exists), so a patrol continues only after `nav_resume`, then `control/set_mode` with its
  own source. The mux disarms the source until it has sent real neutral sticks: the bridge never
  invents them, so the robot stays still until the sticks are centred.
- **`set_mode {mode: auto}`.** One zero, then `control/set_mode` with `auto`. Refused while
  another remote source drives, unless listed in `drive.preempt_sources`.
- **Sticks.** Each joystick ASDU becomes one command, only with a live session, a
  `control/status` younger than `drive.status_timeout_sec`, mode REMOTE with this bridge's
  source and no e-stop; only when its counter is above the last forwarded one; clamped to
  `robot.limits` (`max_vy` 0 for diff kinematics), a value that is not finite becoming zero.
  One zero follows `drive.joy_timeout_sec` (0.3 s) after the last stick. A held stick value is
  never repeated from a timer. Of the sticks that arrive together, the ingress thread forwards
  only the newest; after a STOP they go out as zero until it is confirmed or released
  ([E-stop](#e-stop)).
- **Link loss.** When the live session ends (3 s without the handheld, a STOPDT act, or the node
  stopping) the bridge publishes one zero and leaves the mux mode as it is: AUTO stays AUTO, and
  REMOTE stays REMOTE with the robot stopped. It never switches to AUTO (that would restart a
  paused patrol with nobody watching) and never engages the e-stop. The mux also zeroes the
  robot on its own 0.3 s after the last command, so this holds when the bridge crashes too.

## Protective field size

`field_size {margin, remote_margin, lateral_margin, yaw_margin}` sets the protective field's sizes
(`field.<name>` of the control mux, metres and radians) and keeps them: tuning on the robot, from
the app. Every argument is optional; without any the command only reads them. The command is
always offered: every stack runs the mux.

- The app sends `{"id": 7, "name": "field_size", "args": {"lateral_margin": 0.06}}`. The bridge
  reads the four sizes (`GetParameters` at `<commands.mux_node>/get_parameters`), sets the given
  ones (`SetParameters`), writes the four into `commands.tuning_file` (`~/.dharma/tuning.yaml`,
  section `/**/control_mux_node`, the file's other entries kept, written to a temporary file
  and renamed) and ends with the four sizes in use and `saved`:

  ```text
  {"id": 7, "msg": "protective field size set and saved",
   "data": {"margin": 0.07, "remote_margin": 0.05, "lateral_margin": 0.06,
            "yaw_margin": 0.15, "saved": true}}
  ```

  dharma_bringup reads that file at every start
  ([dharma_bringup](../dharma_bringup/README.md#tuning-file)), so the sizes stay after the app
  closes and after a restart. A change is logged at WARN by the bridge and by the mux.

- Not saved (the file cannot be written, or it is broken and is left as it is): the sizes
  still apply until Dharma restarts, the answer is ok with `saved` `false` and the message
  `protective field size set, not saved: <reason>`, and the error goes to the log.
- `{"reset": true}` (alone) removes the four sizes from the tuning file and answers
  `saved sizes removed: the robot profile's apply after Dharma restarts`; the sizes in use stay
  until then.
- Refused before any call: an unknown name, a value that is not a number, or out of range
  (`margin`, `remote_margin` 0..2, `lateral_margin`, `yaw_margin` 0..1), `reset` with sizes; the
  mux's own refusal (its range) comes back as its reason and nothing is saved.
- The field view's `settings` ([Streams](#streams)) shows the sizes in use.

## Features

`features` switches and tunes the robot's optional safety behaviours from the app, and keeps
them like `field_size`: `make_room` and `retreat` (live parameters `make_room.*`, `retreat.*` of
`commands.follower_node`) and `side_camera` (the live `enabled` of the node `side_camera`, in any
namespace; shadow mode only). The welcome lists `features` only while one of them is available:
the follower has the parameters (looked up every 5 s), or the node `side_camera` runs or
`/side_camera/status` has a publisher. The app's brief: `docs/briefs/s10-features.md` of
DharmaController.

- `{"name": "features", "args": {}}` reads them. The bridge reads each feature
  (`GetParameters`; a feature whose node or parameters are missing is `"available": false`) and
  ends with every feature:

  ```text
  {"id": 7, "msg": "features",
   "data": {"make_room": {"available": true, "enabled": true, "pre_turn_distance": 0.1,
                          "max_distance": 0.7},
            "retreat": {"available": true, "enabled": true, "distance": 0.3,
                        "max_angle_deg": 60.0, "after_sec": 2.0},
            "side_camera": {"available": true, "enabled": true, "mode": "shadow"}}}
  ```

- A change names only the keys that change, e.g.
  `{"make_room": {"pre_turn_distance": 0.15}, "side_camera": {"enabled": false}}`. The bridge
  reads every feature, sets the follower's keys in one `SetParametersAtomically` and the side
  camera's with `SetParameters`, writes each changed feature's keys in use into
  `commands.tuning_file` (`/**/<follower>` nested as `make_room: {...}`, `retreat: {...}`;
  `/**/side_camera` `enabled`; the file's other entries kept) and ends with every feature and
  `saved`, `features set and saved`. Not saved: the values apply until Dharma restarts, the
  answer is ok with `saved` `false` and `features set, not saved: <reason>`. A change is logged
  at WARN.
- `{"reset": true}` (alone) removes the saved values of all three from the tuning file and
  answers with the values in use and `saved`:
  `saved features removed: the robot profile's apply after Dharma restarts`.
- Keys and ranges (narrower than the follower's own): `enabled` true or false for each,
  `make_room.pre_turn_distance` 0..0.3 m, `make_room.max_distance` 0.2..1 m, `retreat.distance`
  0.1..0.5 m, `retreat.max_angle_deg` 0..75 deg, `retreat.after_sec` 0.5..5 s (how long the
  robot stands still in an emergency before it backs away); `side_camera.mode` is `shadow` only.
- Refused before any call: an unknown feature or key, a value of the wrong type or out of range
  (`make_room.max_distance must be 0.2..1 m`), `"mode": "brake"`
  (`side camera braking is not validated`), `reset` with anything else, and a `make_room` or
  `retreat` change while a route runs, its make-room and retreat back-ups included (navigation
  `JOINING`, `FOLLOWING`, `APPROACHING`, `DWELLING`, `PAUSED` or `BLOCKED`):
  `not while the robot drives: stop first`. A `side_camera` switch is taken while driving: in
  shadow mode it never moves the robot. After the read: a change of a feature that is not
  available (`retreat is not available on this robot`). A node's own refusal comes back as its
  reason; a set that worked on the other node stays set and kept (read again).
- The side camera runs outside the stack (its own systemd unit), so dharma_bringup does not hand
  it the tuning file: its saved `enabled` holds after a restart only when that unit passes
  `~/.dharma/tuning.yaml` as a parameter file.

## REMOTE obstacle avoidance

`remote_avoidance {on}` switches obstacle avoidance in REMOTE (`field.in_remote` of the control
mux, see [Safety](../../../../docs/guide/Safety.md)) for the live session. Off, REMOTE ignores the
safety scan and the state's `field` reads `off`; the e-stop and the speed limits stay, and AUTO is
unchanged. The command is always offered: every stack runs the mux.

- The app sends `{"id": 9, "name": "remote_avoidance", "args": {"on": false}}`. The bridge
  answers "running", reads the parameter (`rcl_interfaces/srv/GetParameters` at
  `<commands.mux_node>/get_parameters`), sets it (`SetParameters` at
  `<commands.mux_node>/set_parameters`) and ends with
  `{"id": 9, "msg": "remote obstacle avoidance off", "data": {"on": false}}`, or
  `remote obstacle avoidance on` and `{"on": true}`. Switching off is logged at WARN, on at INFO.
- Refused before any call, negative: `on` missing or not `true` or `false`
  (`remote_avoidance needs args.on (true or false)`), or a missing or stale `control/status`, as
  for every command but `estop`. A missing mux answers `<service> is not available`, no answer
  within `commands.call_timeout_sec` `<service> did not answer`, a mux without the parameter
  `<commands.mux_node> has no field.in_remote`, and a set the mux refuses its reason.
- Session scope: when the session ends (3 s without the handheld, a STOPDT act, an app restart
  that replaces it) or the node stops, the bridge sets the value from before the session's first
  change back, once and without waiting for the answer, and logs
  `remote obstacle avoidance restored`. Later changes in the same session keep that value; a
  session that changed nothing changes nothing. A change whose answer never came counts as made
  (setting the old value back is harmless).
- A bridge that dies without stopping (a crash, SIGKILL) restores nothing: the mux keeps the
  value, and while it is off its `diagnostics` say so at WARN once a second.

## Navigation

- `nav_start`, `nav_stop`, `nav_pause`, `nav_resume` call `navigation/start`, `stop`, `pause`,
  `resume` and answer with their result; a missing service answers
  `navigation/<name> is not available`.
- `nav_start` and `nav_resume` are refused while the robot's own charge task runs
  ([Charging](#charging)).
- `nav_speed {speed}` sets `speed.cruise` of `commands.follower_node`, and only inside the
  `speed` range of the state. Anything else, or a follower that does not answer, is refused.
  Besides it the bridge sets only `controller` of the follower (below) and `field.in_remote` of
  the mux ([REMOTE obstacle avoidance](#remote-obstacle-avoidance)).
- Path controllers: the state (and the welcome) carry `controllers`, the path controllers this
  robot can run (built in, and those of other packages such as `dharma_neupan` whose libraries
  are installed), and `controller`, the one driving routes now, from the follower's latched
  `navigation/controller`; both are empty (`[]`, `''`) until it is heard. A controller with a
  status of its own (at most 16 plain values) adds it to the state under its name, e.g.
  `"neupan": {"solve_ms": 42.0, "min_distance": 0.31, "ok": true, "lane": 0.6}`; the welcome has
  no status.
- Path shift: the state carries the follower's
  `"path_shift": {"active": true, "offset": -0.45, "target": -0.6, "limit": 0.8}` once the
  follower reports it. `active`: path shift passes obstacles on the loaded route
  (`avoidance_mode: path_shift` with a strafing controller that does not avoid itself; false
  without a route and under `neupan`); `offset`: the committed offset in m, +left of the route,
  0 between runs; `target`: the offset it moves to; `limit`: how far it may go
  (`path_shift.max_offset`, `search_offset` while it searches). A number that is not finite is
  `null`; a report without a boolean `active` is left out. The welcome has none.
- `set_controller {name}` sets `controller` of `commands.follower_node` and answers with its
  result (`data: {controller}`); the follower refuses a controller that cannot run there with
  the reason. Refused first: no `name`, no `navigation/controller` heard
  (`the path follower is not running`), a name not in `controllers`
  (`controller <name> is unknown or not installed on this robot (offered: ...)`) and a route in
  progress (`a route is running: stop it first`: navigation `JOINING`, `FOLLOWING`,
  `APPROACHING`, `DWELLING`, `PAUSED` or `BLOCKED`). The active name answers
  `<name> drives already`. The switch lasts until the follower restarts (its `controller`
  parameter in the robot's configuration is the default).

## Routes

Routes are the files `<commands.sites_dir>/<site>/routes/*.csv` of the active site, the one
`site/status` names. The stack has no route list service, so the bridge reads the directory
itself: it must run on the computer that holds the sites, with the same `sites_dir` as the path
loader.

- `record_start`, `record_stop` call `route/start`, `route/stop`. The recorder has no status
  topic, so the state's `recording` is kept by the bridge: true after a started recording,
  false after any answer to `record_stop`, a `route/saved` event or a change of site.
- `mark_stop {dwell}` calls `route/mark_stop_point` with the dwell in seconds; a dwell that is
  not a finite number above 0 is refused.
- `list_routes` answers `[{file, created}]`, newest first, as many as fit in one answer.
  `route_info {file}` answers `{file, points, created}`, the points `[x, y, dwell]` in metres
  thinned until the answer fits, stop points kept; a route whose stop points alone do not fit
  fails with `route too large for one answer`.
- `load_route {file}` calls `navigation/load_path` with `<site>/routes/<file>`. `file` must be a
  route name such as `20261015_093012.csv`; a path, or any name outside the site, is refused
  before a file is read. Without an active site both are refused with
  `no active site: load a site first`.
- `delete_route {file}` moves the route to `<site>/routes/.deleted/<file>` by one rename, never
  a copy, so it can be restored by moving it back (a name already there gets `-1`, `-2`, ...
  before `.csv`), and answers `deleted <file>` with `data: {file}`. `list_routes` then leaves
  it out; it never lists `.deleted`.
- `delete_route` is refused before anything moves, negative, in one line that never holds a
  path: a `file` that is not a route name, no active site, `no route <file> in <site>`, the
  route being recorded (`<file> is being recorded: stop the recording first`) and the loaded
  route (`<file> is the loaded route: load another route first`). A move that fails answers
  `<file> could not be deleted`; the reason goes to the log.
- `rename_route {file, to}` gives a route of the active site the name `to`: 1-48 of `a-z`,
  `0-9`, `_` and `-`, the first `a-z` or `0-9`; a trailing `.csv` is taken, and the bridge adds
  it. It answers `renamed <file> to <new file>` with `data: {file}`, the new file. The route
  keeps its time, so `list_routes` lists it in the same place. No file is ever replaced, not
  even one made while the command runs: the new name is taken in one step that fails when the
  name exists (a hard link, then the old name unlinked; `renameat2` with `RENAME_NOREPLACE`
  where the file system has no hard links).
- `rename_route` is refused before anything is renamed, negative, in one line that never holds
  a path: a `file` that is not a route name, a `to` that is not a name
  (`to must be a route name: 1-48 of a-z, 0-9, _ and -, first a-z or 0-9`), the same name
  (`<file> already has that name`), no active site, `no route <file> in <site>`,
  `<new file> already exists` (a file or a folder), and a route in use, as `file` or as the new
  name: the route being recorded (`<file> is being recorded: stop the recording first`), the
  loaded route (`<file> is the loaded route: load another route first`), a route that a
  `load_route` of this bridge is loading (`<file> is being loaded: wait for load_route`) and one
  whose `load_route` got no answer (`<file> may still be loading: load another route first`).
  A rename that fails answers `<file> could not be renamed`; the reason goes to the log.
- The loaded route is neither deleted nor renamed, whether navigation drives it or not, and no
  route is renamed to its name: the follower would still drive a route that is no longer
  listed, and the path loader loads the route of its name again at its next start. No topic
  names it, so the bridge reads the file in which the path loader remembers it,
  `commands.loaded_route_file` (the path loader's `remember_file`, `~/.dharma/last_route`: the
  bridge must run as the same user); without that file, or when it holds no path, the route the
  bridge loaded last in this site.
- The path loader names a route in that file only once it has loaded it, so a route that a
  `load_route` of this bridge is loading is refused as well:
  `<file> is being loaded: wait for load_route` until the call answers. After a call that got
  no answer (`navigation/load_path did not answer`, or its session ended first) the path loader
  may still load and remember the route, so it stays refused,
  `<file> may still be loading: load another route first`, until a later `load_route` has
  loaded a route (the path loader answers its calls in turn). A call that never went out
  (`navigation/load_path is not available`) refuses nothing; a load that another client started
  is not known.
- The route being recorded is the file that the answer of `route/start` names
  (`recording <path>`), so only a recording this bridge started is known; while one runs whose
  answer named no file, every route is refused. No route is renamed to its name either: the
  recorder would write over it. A recording started elsewhere, or before the bridge restarted,
  is not known: its file moves or gets the new name, and the recorder writes the old name again
  with its next waypoint.
- The route stream (`M_RP_NA_1`, `{"t":"route","points":[[x, y, dwell], ...]}`, map frame,
  at most `telemetry.route_max_points` with every stop point kept) is sent from
  `navigation/waypoints`: to a new session, on every change, and on `get_route`.
- Not reported yet: `mission` (route name and laps), which `navigation/status` does not carry.

## Sites

A site is one place the robot works, one site per mall: the directory
`<commands.sites_dir>/<site>` with its map (`map.yaml`), tag poses, charging point
(`charging_point.json`) and `routes/*.csv`
([Mapping and Sites](../../../../docs/guide/Mapping-and-Sites.md#from-the-app)). One site is
active, the one `site/status` names: routes are recorded into, listed from and loaded from it
only. A site name is 1-48 of `a-z`, `0-9`, `_` and `-`, the first `a-z` or `0-9` (a route name
without `.csv`).

- The welcome's `commands` always has `list_sites`, `load_site`, `mapping_start`,
  `mapping_save`, `mapping_stop`, `rename_site` and `delete_site`. A stack part that does not
  run makes a command fail (`<service> is not available`, `<service> did not answer`, or
  `no site status: the site manager does not run` while no `site/status` was heard); it never
  leaves the list.
- Every answer is one line without a path, and a negative one carries no data. A message of the
  stack is passed on as its first line with each path cut to its last part
  (`saved /home/u/dharma/map/b/map.yaml: 812x640, 1234 m2` becomes
  `saved map.yaml: 812x640, 1234 m2`); service names such as `mapping/stop` stay.
- Refused before any call, first: a `site` that is not a site name
  (`site must be a site name: a-z 0-9 _ -, 1-48, starting with a-z or 0-9`, with `to` for the
  new name of `rename_site`) and an `origin`, `reset` or `save` that is not `true` or `false`
  (`<flag> must be true or false`); then each command's own refusals and the busy rule. Like
  every command but `estop`, all seven need a fresh `control/status`.
- `list_sites {}` answers `<n> sites` (all of them) and
  `[{site, active, map, mapped, routes, dock}]`, sorted by name: `active` as `site/status` says
  (all false before it is heard), `map` whether `map.yaml` exists, `mapped` its time (s since
  the epoch, only with `map`), `routes` the routes as `list_routes` counts them (never thinned),
  `dock` whether `charging_point.json` exists. The list is thinned to fit one answer, the active
  site always kept; the trash and names that are not site names are never listed.
- `load_site {site, origin}` makes `site` the active site: it answers "running", calls
  `site/load` (awaited `commands.long_call_timeout_sec`), which restarts localization with the
  site's map, tags and charging point, and, with `origin` true, `localization/assume_origin`.
  Positive: `loaded <site>`, `loaded <site>, localized at its start point`, or
  `loaded <site>, not localized: <why>` (the site is loaded all the same), with
  `data: {site, localized}`: `localized` says that this command set the pose at the start
  point; the state's `localization` stays the truth. Refused: `no site <site>`. The active site
  again answers `<site> is already the active site` without a call; with `origin` true it only
  calls `localization/assume_origin` (`<site> localized at its start point`, else negative).
- `origin` true is the operator's word that the robot was switched on at the site's start point.
  On the S10, which localizes with `assume_start_origin`, a site mapped from the boot pose has
  its map frame there, so `assume_origin` localizes it; a site with tags localizes from a tag
  instead.
- `mapping_start {site, reset}` maps `site`, which becomes the active site: it answers
  "running", calls `mapping/start` (awaited `commands.long_call_timeout_sec`) and answers with
  the site manager's message and `data: {site}`. A new name maps a new site from where the robot
  stands (on the S10 its frame is where the robot was switched on). The active site with `reset`
  false continues its map where the site manager can (on the S10 only in the same run). `reset`
  true archives the site's map, tag poses, charging point and all its routes, then maps it from
  the start. Another existing site without `reset` is refused:
  `<site> is not the active site: load it first, or map it again from the start`.
- `mapping_save {}` calls `mapping/save`: `map of <site> saved` with `data: {site}`. Refused
  while not mapping: `not mapping: start mapping first`.
- `mapping_stop {save}`: with `save` true while mapping it calls `mapping/save`, then
  `mapping/stop` (a failed save ends it negative and mapping goes on), and answers
  `map of <site> saved, mapping stopped`; otherwise it calls `mapping/stop` and passes on its
  `mapping stopped` or `not mapping`. `data: {site, saved}`, `site` empty while not mapping.
  Without a save the map since the last save is lost; the site stays the active site.
- `rename_site {site, to}` renames a site that is not the active one, never over another:
  `renamed <site> to <to>` with `data: {site}`, the new name. Refused: `no site <site>`,
  `<site> is the active site: load another site first`, `<site> already has that name`,
  `<to> already exists` (a file or a folder).
- `delete_site {site}` moves a site that is not the active one into the robot's trash,
  `<commands.sites_dir>/.deleted/<site>` (`<site>-1`, `<site>-2`, ... when taken), by one
  rename: `deleted <site>` with `data: {site}`. It is never listed again and comes back only by
  hand on the robot, moved back. Refused: `no site <site>`,
  `<site> is the active site: load another site first`.
- A rename or move that fails answers `<site> could not be renamed` or
  `<site> could not be deleted`; the reason goes to the log.
- **Busy rule.** `load_site`, `mapping_start`, `rename_site` and `delete_site` are refused while
  the robot is busy, the first of these answering: a dock patrol runs, also between its steps
  (`a dock patrol is running: nav_stop ends it`, [Dock patrol](#dock-patrol)), a route runs
  (`nav` `JOINING`, `FOLLOWING`, `APPROACHING`, `DWELLING`, `PAUSED` or `BLOCKED`:
  `a route is running: stop it first`), a route is being recorded
  (`a route is being recorded: stop the recording first`), docking
  (`the robot is docking: wait for it or stop docking first` while the state's `docking` is
  `going`, `aligning`, `program`, `docked` or `undocking`, which names every phase, also those
  in which docking drives nothing; while `docking/status` is not heard, while `control/status`
  names a docking source; `the robot's charge task runs (<state>)` while the driver's
  `charge_state` is not `idle`), mapping (`mapping <site>: stop mapping first`), a `load_site`
  or `mapping_start` of this bridge (`a site change is running: wait for it`) and `record_tags`
  or `record_tag` (`tags are being recorded: wait for the recording`). Never blocked: `estop`,
  REMOTE driving, `list_sites`, `mapping_save` and `mapping_stop`; not being localized blocks
  nothing.
- While a site change of this bridge runs, `load_route`, `delete_route`, `rename_route`,
  `record_start`, `record_tags`, `record_dock_pose` and `clear_dock_pose` are refused as well:
  `a site change is running: wait for it` (the routes directory follows `site/status`, which
  `site/load` publishes before it answers).
- A site change, `record_tags` or `record_tag` whose session ends runs on without an answer: it
  holds the busy rule until it ends (a `load_site` still calls `localization/assume_origin` when
  asked), not until its timeout.
- `list_routes {site}` and `route_info {file, site}` read another site's routes, read-only
  (`<n> routes in <site>`, the same data); without `site`, or with the active one, as in
  [Routes](#routes); `no site <site>` when there is none. A command that loads or changes a
  route (`load_route`, `delete_route`, `rename_route`) with a `site` that is not the active one
  is refused: `<site> is not the active site: load it first`. The routes of another site and
  `list_sites` are read outside the bridge's lock, as `list_routes` is, and answer only the
  session that asked.
- A site change leaves the follower its route, and the follower also takes routes the bridge
  never sees (`navigation/set_path`: docking at the charging point, the planner). So after a
  site change, or a new map of the active site (`mapping_start` with `reset`), `nav_start` and
  `nav_resume` are refused, `the loaded route is not of <site>: load one of its routes first`,
  until `navigation/waypoints` came again, and while the route the path loader holds is not a
  file of the active site's `routes/`. The bridge reads it from the file
  `commands.loaded_route_file` names (the path loader's `remember_file`: the bridge must run as
  the same user); without that file, `navigation/waypoints` after the change is enough.
  `nav_stop` and `nav_pause` are never refused by it.
- The state's `site` is the active site, `""` when there is none or before `site/status` is
  heard. `mapping: {site, scans, rejected, area}` is there only while the active site is being
  mapped: `scans`, `rejected` (scans the mapper refused) and `area` (m², rounded to 0.1) from
  `mapping/status` of that site, each left out until it is heard.
- `load_site` and `mapping_start` end within `commands.long_call_timeout_sec` +
  `commands.call_timeout_sec` (67 s; the app waits 90 s after "running"), `mapping_save` and
  `mapping_stop` within `commands.long_call_timeout_sec` (the site manager may take its
  `service_timeout_sec` + 2 s for each call; a stop with a save gives each call half), the
  other site commands at once.

## Localization

- `localize` calls `localization/start`: localize from a tag in view.
- `tag_localization {mode}` chooses when tags localize the robot. `manual`: only on `localize`
  (the app's button), a tag in view changes nothing otherwise: localization's
  `tag.auto_localize` and `tag.auto_correct` both off. `auto`: any tag in view localizes the
  robot when it is not localized and corrects it while localized (both on). It sets both on
  `localization_node` and keeps them in `commands.tuning_file` (section
  `/**/localization_node`, like `field_size`), so the mode holds after a restart; the answer's
  `data` is `{mode, saved}`. Without args it answers the mode in use (`data.mode`: `auto`,
  `manual`, or `mixed` when the two parameters were set apart by hand). Refused: another mode
  or another arg.
- `record_tags` calls `localization/record_tags`, which answers only after its recording
  (`record_duration_sec` of the localization node, up to 60 s); it is awaited
  `commands.long_call_timeout_sec` (65 s) instead of `commands.call_timeout_sec`.
- `trip_reset` calls `odometry/trip_reset`. It is offered in the welcome only when the bridge
  has received `odometry/trip`, that is when the trip meter of the odometry monitor is on; the
  app then shows the reset.
- `record_dock_pose` calls `localization/record_dock_pose`: with the robot resting on its
  charging pile, its map pose becomes the active site's
  [docked pose](../../estimation/dharma_localization/README.md#on-the-dock). Localization
  refuses off the pile, while settling, while not localized or uncertain, and when localized
  from the docked pose itself. It waits at most 5 s for site_manager; the bridge awaits it
  `commands.long_call_timeout_sec`.
- `clear_dock_pose` calls `site/clear_dock_pose`: site_manager forgets the active site's docked
  pose (kept as `dock_pose.json.bak`).
- Both take no arguments and answer with the service's success and message. They are offered in
  the welcome only while `localization/record_dock_pose` exists, that is while localization runs
  with `dock.enabled`; a session opened before localization came up sees them at its next
  session.
- The state's `localization` is `none` while not localized, else the source: `tag:<frame>`,
  `origin` (map = odom), `scan_match`, with the words `Pose Estimate` (`pose_estimate`), `Dock`
  (`dock`, the robot on its pile), `Dock origin` (`dock_origin`, the map started on the pile)
  and `Carried over` (`carried_over`, the pose kept over a driver restart); `localized` without
  a source. The app shows a word it does not know as other. `loc_msg` is localization's own
  message, as `nav_msg` is navigation's: why it is not localized (the site has a docked pose and
  the robot is not on its dock: dock it, or set a pose estimate), what the start waits for, a
  refused fix on the pile.

## Tags

The operator declares and records the tags of the active site from the app, by name: the app
asks for the name, the marker id and the size, then records. Every tag declared so is AprilTag
`tag36h11` (ids 0..586); the app sends no family. The site manager keeps them in the site's
`tags.json` ([Mapping and Sites](../../../../docs/guide/Mapping-and-Sites.md#record-the-tags)),
so each site has its own tags and loading another site shows its tags. The brief for the app,
with every argument, answer and refusal:
[docs/briefs/tag-record.md](../../../../docs/briefs/tag-record.md).

- `record_tag {name, id, size, role?, replace?, family?}` declares the tag in the active site
  (`site/declare_tag`), then records its map pose (`localization/record_tag`): localization
  waits up to `tag.record_wait_sec` (10 s) for the tag to come into view of a camera, at most
  `tag.max_distance_m` (4 m) away, records it alone over `tag.record_duration_sec` (2 s) with the
  quality rules of `record_tags`, and saves it. `name` is the operator's label, 1-48 characters
  without a line break or a space at the ends, unique in the site and not the frame of another
  tag (`tag36h11:9` for id 5); `id` an integer 0..586; `size` the edge of the black square in m,
  0.01..2.0; `role` `""` or `dock` (left out: a new tag has none, an existing one keeps its
  own); `family`, when given, must be `tag36h11`. A new tag gets the TF frame `tag36h11:<id>`,
  the frame apriltag_ros gives it without a table; the ArUco detector (the default) takes it
  from `site/tags` at once. A pose without declaration under that frame (a `tags.json` from
  before declarations, also renamed) becomes the declared tag, its pose kept; with another id
  it is refused
  (`<name> holds a pose without declaration under <frame>: replace declares it anew`). The same
  name with the same id and size is recorded again (its declaration kept); another id or size
  is refused unless `replace` is true. `replace` declares the tag anew without its pose, also
  with the same id and size.
- A surveyed tag in view corrects the robot's position, so localization refuses to record it
  while `map -> odom` comes from it (`circular`). The answer says what to do:

  - without `replace` (the pose stays):
    `<name> not recorded again, its previous pose stays: the robot is localized from this tag; record_tag with replace true clears its pose, then localize again (the dock, another tag or a pose estimate) and record it`;
  - with `replace` the pose is cleared first, so the tag corrects nothing any more:
    `<name> declared but not recorded: the robot is localized from this tag; localize again (the dock, another tag or a pose estimate), then record it`.

  Once the robot is localized again without it, `record_tag` records it.

- Positive:
  `<name> recorded as <frame> from <n> detections (<cm> cm, <deg> deg)`, with
  `data: {name, frame, id, family, size, role, surveyed, x, y, z, yaw, site}` (map frame, m and
  rad; `yaw` the way the printed tag faces; `site` the site whose `tags.json` holds it).
- Refused before any call: the args' rules, `a site change is running: wait for it`,
  `tags are being recorded: wait for the recording`,
  `no site status: the site manager does not run`, `no active site: load a site first`,
  `not localized: localize first, a tag is saved as a map pose` (the state's `localization` is
  `none`), `localization is uncertain: localize again, a tag is saved as a map pose`
  (localization `UNCERTAIN`, past `estimator.max_sigma_xy` or `max_sigma_yaw_deg`, while the
  state's `localization` still names the source),
  `the site has 50 tags, the most the app lists: delete one first` (a new name), and what the
  site manager would refuse on the tags of `site/tags`:
  `id <id> is taken by <name>`, `<name> is the dock tag: one per site`,
  `<name> is already tag36h11 id <id>, <size> m: replace declares it anew`,
  `<name> is the frame of tag36h11 id <n>: choose another name`,
  `<name> is the frame of <other>: choose another name`.
- A recording that fails keeps the declaration:
  `<name> declared but not recorded: <why>; record_tag again to record it` (a tag surveyed
  before: `<name> not recorded again, its previous pose stays: <why>`), where `<why>` is
  localization's reason, e.g. `tag36h11:5 not in view closer than 4 m within 10 s`, or
  `tag36h11:5 not saved: deleted or changed in the tags file meanwhile` (another client changed
  the tag while it was recorded). `record_tag` holds the busy rule like `record_tags` and
  answers within `commands.long_call_timeout_sec` (65 s; the app waits 90 s after "running"):
  its two calls share it, and `localization/record_tag` gets what is left as `timeout_sec`
  (less 0.5 s) and shortens its wait to fit. `edit_tag` and `delete_tag` await the site manager
  as long.
- `edit_tag {name, to?, id?, size?, role?, family?}` changes the fields given
  (`site/edit_tag`): `to` renames it and keeps its pose; another `id`, `size` or `family`
  (`tag36h11` only, to turn a hand-declared tag of another family into one) clears the pose,
  so it is recorded again, and a frame named after the id follows the new id (a tag without a
  name goes by its new frame). Positive: `<name> changed`,
  `<name> changed, not surveyed any more: record it again` or `<name>: nothing to change`,
  with the tag and the `site` as `data`. Refused:
  `no tag <name>`, `<to> is the name of another tag`,
  `tag36h11:<id> holds a pose without declaration: delete it first`,
  `<name> holds a pose without declaration: record_tag with its id and size declares it` (an
  `id`, `size` or `family` for such an entry; `to` and `role` work), and the rules above.
- `delete_tag {name}` removes the tag, its declaration and its pose (`site/delete_tag`):
  `<name> deleted` with `data: {name, frame, site}`. Refused: `no tag <name>`.
- `edit_tag` and `delete_tag` are refused like `record_tag` while a site change or a recording
  runs and without a site, never for localization. A tag's name in a message stays whole when
  the bridge cuts paths from the site manager's messages (`Lt2 /Lobby changed`).
- The state's `tags` lists the active site's tags from `site/tags`, sorted by name, at most 50:
  `[{name, frame, id, family, size, role, surveyed, x, y, yaw}]`, `x`, `y` (m, map frame,
  rounded to 1 mm) and `yaw` (rad, the way the printed tag faces) only while `surveyed`. A tag
  declared by hand without a name goes by its frame; an entry with a pose only (a `tags.json`
  from before declarations) shows `id` -1, `family` `""` and `size` 0. The state carries `tags`
  only when the list changes (in 3 states in a row) and once a second, not in all 10 states a
  second: a state without `tags` leaves the list as it was, and none carries it before
  `site/tags` is heard (`[]`: a site without tags). A tag takes about 140 B, 50 tags about 7 KB
  once a second. The site manager republishes `site/tags` at once after a declaration, an edit
  or a deletion; a new survey shows within its `refresh_sec` (2 s), the answer of `record_tag`
  carries it at once.
- The state's `tags_seen` lists the **names** of the site's tags the camera sees right now:
  a tag whose newest detection (its TF to the base) is at most 1 s old (the front camera gives
  about 3 images a second), looked up every 0.25 s. Names only, sorted, never the frames or ids:
  the app labels the tags in view with them. Absent while no tag is in view. It comes from the
  detector, not from localization: in manual tag localization a tag in view is listed although
  it corrects nothing.
- With `fiducials_detector:=apriltag` (apriltag_ros instead of the ArUco detector) the size
  entered in the app is not used: apriltag_ros reads no `site/tags`. Without a tag table it
  names every tag `tag36h11:<id>` and estimates each one with its single `size` (0.16 m in
  dharma_perception's parameters), so a tag of another size is placed at a wrong distance; with
  a table it publishes only the ids it lists, under the table's frames. Record tags of that one
  size, or give the table each tag under frame `tag36h11:<id>` with its size and restart
  apriltag_ros.

## Docking

The docking commands drive [docking_node](../../navigation/dharma_navigation/README.md#docking)
and are offered, all four, once the bridge has heard `docking/status`: the app shows docking only
when the welcome's `commands` has `dock_start`. `dock_patrol` ([Dock patrol](#dock-patrol)) is
offered with them.

- `mark_dock {}` stores the robot's pose in the map as the active site's charging point
  (`site/set_charging_point` of site_manager_node, written to the site's
  `charging_point.json`). Positive: `charging point set`, `data: {x, y, yaw}` (m, m, rad, map
  frame). Refused before any call: no active site (`no active site: load a site first`), not
  localized (`not localized: the charging point is a map pose`), the robot on or at the dock
  while `docking/status` is fresh (its charging program runs, docked, leaving the dock, or a
  `charge_state` other than `idle`) or while the bridge's own `charge_state`
  ([Charging](#charging)) names a task (for example
  `the robot is docked: dock_stop first, then mark the point in front of the dock`: the point
  is the pose in front of the dock, not the dock), no map pose younger than
  `docking.pose_max_age_sec` (`no robot pose in the map: <why>`); the site manager's own
  refusal is passed on.
- `dock_start {}` calls `docking/dock`, `dock_stop {}` `docking/undock`, `dock_cancel {}`
  `docking/cancel`, and answers with docking_node's `success` and one-line `message` (for
  example `docking started: going to the charging point (3.2 m)`, or a refusal such as
  `site yard has no charging point: mark_dock sets it`). docking_node chooses the dock tag or the
  charging point; `dock_cancel` stops going and aligning but never the robot's own charging
  program (its refusal says to use `dock_stop`). `dock_stop` is not refused for the e-stop:
  Dharma's e-stop does not stop the robot's own program, `dock_stop` does.
- The state's `docking` is `{state, message, charging}`: `state` one of `idle`, `going`,
  `aligning`, `program`, `docked`, `undocking`, `failed`, the message of docking_node, and
  whether the robot charges. A tag docking's phases are folded in: `searching`, `centering`,
  `settling`, `engaging` are sent as `aligning`, `approaching` and `backing_off` as `going`, the
  charge hooks (`charging`) as `program`. `docking` is left out while `docking/status` is older
  than `docking.status_timeout_sec` (3 s; docking_node publishes it at its `status_hz`, 2 Hz).

## Dock patrol

Most patrols start with the robot on its dock and end there. `dock_patrol {}` runs the loaded
route that way: the robot leaves the dock (when it rests on it: `docking` is `docked`, or the
driver's `charge_state` is `charging`), runs the route, and docks at the active site's charging
point once the route is done (a `loop_route` lap after lap until its last). Off the dock it runs
the route at once.

- **Refused before anything moves**, the first of these answering: a dock patrol runs
  (`a dock patrol is running: nav_stop ends it`), `docking/status` stale
  (`no docking status: docking_node does not run`), `e-stop engaged: release it first` (also a
  STOP not yet shown by `control/status`), `REMOTE mode: switch to AUTO first` (any source),
  `no active site: load a site first`, no charging point
  (`the active site has no charging point: mark_dock sets it`, from `site/status`),
  `mapping <site>: stop mapping first`,
  `not localized: the route and the charging point are map poses`, docking under way
  (`the robot is docking: wait for it or stop docking first`: `going`, `aligning`, `program`,
  `undocking`), the robot's charge task off the dock (`the robot's charge task runs (<state>)`:
  `docking`, `undocking`, `error` unless docked), no route (`no route loaded: load_route first`:
  no `navigation/waypoints` heard), a route runs (`a route is running: stop it first`), the
  follower paused for a critical battery (`the battery is critical: let it charge first`), the
  route guard of `nav_start` ([Sites](#sites)), a site change of this bridge.
- **Answer.** "running", then after its first call: `dock patrol started: leaving the dock` or
  `dock patrol started: the route runs, then docking`, else negative with why
  (`undocking failed: <docking_node's answer>`, `starting the route failed: <the follower's>`,
  or how it ended meanwhile).
- **Steps.** `docking/undock`; then the robot stands off the dock (`docking` `idle`, the
  driver's `charge_state` `idle` or not read) for `docking.patrol_settle_sec` (6 s: the S10
  driver keeps its hands off 5 s after `idle`), and waits for a fresh `control/status`, AUTO and
  localization. The route is given to the follower again, `navigation/set_path` (`source`
  `dock_patrol`, not processed again) with the route as `navigation/waypoints` last brought it
  (the route the app shows; since a docking the follower holds docking's legs), then
  `navigation/resume` (a released e-stop holds the follower; on the dock `nav_resume` is
  refused) and `navigation/start`. When `nav` is `GOAL_REACHED` after the route ran,
  `docking/dock`; docking_node drives to the charging point, aligns, and the robot's own program
  docks it. A wait without an end of its own fails it after `docking.patrol_wait_sec` (60 s):
  the robot not leaving the dock (docking_node times its own undocking), the route not ready to
  start or not running after its start, docking not going on, `docking/status` missing. The
  route itself has no time limit. The bridge's own calls are awaited as long.
- **State** `dock_patrol: {phase, message, route}`, from the first dock patrol on (the last one
  stays until the next): `route` is the route's file, `message` what the phase waits for, the
  docking message while docking drives, or why it ended. `phase`: `undocking`, `starting`,
  `patrolling`, `returning` (docking `going`), `docking` (`aligning`, `program`), then one of
  `docked`, `failed`, `cancelled`.
- **While it runs** `nav_pause` and `nav_resume` work as always, and REMOTE pauses the route as
  always (back in AUTO, `nav_resume`). `nav_start` and another `dock_patrol` are refused
  (`a dock patrol is running: nav_stop ends it`) and the busy rule holds the site. A docking
  started meanwhile (`dock_start`, the robot's own `dock`) is followed to its end.
- **Ends.** `estop` (also the driver's `emergency_stop`, and any e-stop `control/status`
  reports) ends it at once, `failed` `e-stop engaged`, from the ingress thread too: nothing
  follows it, the route is stopped (`navigation/stop`), docking ends its own driving on the
  e-stop. `nav_stop` and `dock_cancel` end it, `cancelled` `ended by <name>`, and stop the
  route and cancel docking (`docking/cancel`) besides their own call. A call in flight at the
  end makes no further call (the start's `navigation/resume` and `navigation/start` stay out),
  and one that succeeds after the end is undone (`navigation/stop` for the start,
  `docking/cancel` for the dock). The robot's own program leaving or entering the dock is never
  interrupted (the e-stop interrupts it through the driver, [Charging](#charging)). A route that
  ends otherwise (`OFF_PATH`, `FAILED`: `failed`; stopped elsewhere: `cancelled`) and a docking
  that ends otherwise (`failed`, REMOTE ends docking's driving too; cancelled elsewhere or left
  with `dock_stop`: `cancelled`) end it without another step: the robot stays where it is, and
  `dock_start` brings it back.
- **Without the session.** It runs in the bridge, not in the app: a session that ends (a lost
  link) only drops its answer; the robot finishes the route and docks, and the next session
  sees the phase in the state. A restart of the bridge ends it: the follower runs its route on,
  without the docking after it.

## Robot commands

The robot driver's own services (stand up, sit down, gaits, speed gears; the
[driver contract](../../../../docs/guide/Driver-Contract.md#services)) are offered as one command,
`robot_command`, for the names in `commands.robot_commands` only. Set the list in the robot
folder's `stack.yaml` and start the bridge with it as `params_file`:

```yaml
/**/bridge_node:
  ros__parameters:
    commands.robot_commands: [stand_up, sit_down, emergency_stop, control_right]
```

- The welcome carries the list as `robot_commands` (empty: none, and `robot_command` is not in
  `commands`). The app shows one button per name.
- The app sends `{"id": 7, "name": "robot_command", "args": {"name": "stand_up"}}`, or the listed
  name as the command itself, `{"id": 7, "name": "stand_up"}` (what DharmaController sends): the
  same command, unless the bridge has a command of that name, which stays the bridge's. The bridge
  answers "running", calls `std_srvs/srv/Trigger` at `<robot.driver.namespace>/<name>`
  (`/robot/stand_up` for the default namespace) and ends with the driver's answer:
  `{"id": 7, "msg": "<the driver's message>", "data": {"name": "stand_up"}}`, positive when
  `success` is true, negative (no `data`) when it is false.
- Refused before any call, negative: a name that is not listed
  (`not a robot command: <name>`), a missing name (`robot_command needs args.name`). A missing
  service answers `<service> is not available`, no answer within
  `commands.robot_call_timeout_sec` (10 s) `<service> did not answer`.
- A listed name must be one ROS name (letters, digits, `_`; no slash, so a call never leaves the
  driver namespace) and listed once; anything else stops the node at start.
- `emergency_stop` is the driver's soft stop and never replaces Dharma's e-stop: the bridge
  first does what `estop` does (one zero, the request on `control/estop_request`, the engage
  service when it is not confirmed in 0.2 s), unanswered, then calls the driver. It is accepted
  while `control/status` is missing or stale, like `estop`. Use `estop_release` afterwards. The
  executor handles it, in arrival order: a stick that comes after it waits for its hold
  ([Ingress](#ingress)). Its client is made at start, also when only `drive.charge_state_topic`
  is set, so the stop waits neither for a new client nor for its discovery.

## Charging

A robot with an auto-charge of its own (the S10's `dock` robot command) docks, charges and
leaves the dock by itself, and anything else that moves it meanwhile breaks the task. With
`drive.charge_state_topic` set, the bridge reads the driver's latched `charge_state` (a relative
name is under `robot.driver.namespace`) and stands down while it is not `idle` (`docking`,
`charging`, `line_charging`, `undocking`, `error`; `line_charging` is charging by cable, where
the driver keeps its hands off too):

- sticks are dropped, as outside REMOTE (the driver forwards no `cmd_vel` then either);
- `navigation/pause` is called once when the task begins, with or without a session, so a route
  left running does not drive off when the task ends; `nav_start` and `nav_resume` are refused
  (`the robot's charge task runs (charging)`) until `charge_state` is `idle` again, and a paused
  route then waits for `nav_resume`;
- the state's `field` is `off`: the protective field gates nothing while the robot's own program
  drives, so the dock's walls show no `stop` or `limited` in the app; `charge` names the task;
- `estop` also calls the driver's `emergency_stop` (below); `set_mode` and `robot_command` are
  unchanged (the driver refuses what would break the task; its `emergency_stop` and `undock`
  pass).

Dharma's e-stop stops Dharma's commands, but the robot's own program does not stop on them: the
driver forwards no `cmd_vel` meanwhile, zeros neither. So while `charge_state` is not `idle`,
`estop` does what the robot command `emergency_stop` does: Dharma's e-stop first, unanswered,
then `<robot.driver.namespace>/emergency_stop` (a service of every driver, listed in
`commands.robot_commands` or not), whose answer is the command's. The driver's soft stop stops
the robot and ends the task in an error (the S10: `Charge` 4, cleared with the vendor remote or
app). A missing or silent driver makes the answer negative: then only the hardware e-stop stops
the robot. Until the first `charge_state` that is not `idle` (the robot's next status report
after `dock`) `estop` is Dharma's alone.

The log says when a task begins and when it ends. Empty (the default) reads nothing and changes
nothing. The robot folder's `stack.yaml` sets it for a robot whose driver publishes
`charge_state`:

```yaml
/**/bridge_node:
  ros__parameters:
    drive.charge_state_topic: charge_state
```

## E-stop

`estop` is accepted on the live session in any mode, also while `control/status` is stale. The
ingress thread handles it as it arrives, before the sticks that came with it (the executor does
while the robot's own charge task runs, [Ingress](#ingress)). The bridge holds the sticks
(below), publishes one zero on `control/remote/<drive.source>/cmd_vel` and the reason
`<drive.source>` on `control/estop_request`, and answers "running" in the same send. The app
sends a STOP several times (the same id at 0, 5 and 10 ms, then again until it is answered):
the copies are answered again from the ledger and request nothing more. When `control/status`
does not report the e-stop within 0.2 s the bridge also calls `control/estop/engage`. The answer
is positive only once `control/status.estop` is true, negative
(`e-stop not confirmed by control/status`) after 1 s. When the session ends first (STOPDT, an
app restart that replaces it), the e-stop still runs to its end, engage call included; only its
answer is dropped. While the robot's own charge task runs the driver's `emergency_stop` is
called too and answers `estop` ([Charging](#charging)).

From the STOP until `control/status` shows the e-stop, the bridge **holds the sticks**: every
stick it would forward goes out as zero, never dropped, so the mux sees a live source that
stands still. The hold has no timeout, and the negative answer does not end it. It ends when
`control/status` shows the e-stop (the mux latch takes over), when the session ends, or when
`estop_release` answers `e-stop was not engaged` (the STOP never latched, and the operator
released it). A listed `robot_command` `emergency_stop` holds the sticks the same way, and the
sticks that come after it wait for its hold.

`estop_release` releases only the bridge's own e-stop: it calls `control/estop/release` only
when every reason in `control/status.estop_reasons` is `<drive.source>`. Any other reason (the
RViz panel, the health monitor, an internal error, the engage service, the hardware e-stop)
refuses it with `e-stop also engaged by: <reasons>; release it there`. A release while nothing
is engaged answers positive without a call. After a release every source must re-arm and the
follower stays paused until `nav_resume`. Known limit: the mux release clears every reason, so
a reason added between the check and the call is cleared too; a per-owner release needs the mux
to support it.

A handheld that was told `busy` has no session and cannot stop the robot: that is the hardware
e-stop's job.

## Security

- The key and the password are **files of mode 0600** named by `link.key_file` and
  `link.password_file`, never ROS parameters (any node can read a parameter). The node refuses
  to start without both, or when either file is readable by group or others. They never appear
  in a log, a parameter or a status message.

  ```bash
  mkdir -p ~/.dharma/bridge && cd ~/.dharma/bridge
  python3 -c "import secrets; print(secrets.token_hex(32))" > key && chmod 600 key
  printf '%s\n' '<password>' > password && chmod 600 password
  ```

  The app needs the same key (64 hex digits) and password.

- The cryptography protects the radio link only. The ROS graph behind the bridge is open: any
  node on the robot's network can publish the same topics and call the same services.
- The camera frames and the lidar scan travel in the sealed session. WebRTC does not: the app
  asks MediaMTX on `video.host` over plain HTTP (WHEP), so with `"auth": "none"` anyone on that
  network can watch the cameras. With `video.user` set, its password is a file of mode 0600
  (`video.password_file`, read like the key), sent to the app only in the sealed welcome; use a
  MediaMTX user that may only read. `ffmpeg` gets it in its RTSP address, which other users of
  the robot computer can read in the process list.
- An APDU that arrives below the highest counter is taken only within
  `drive.reorder_grace_sec` (0.25 s) of the first higher one, so a held-back datagram does not
  stay valid. New key agreements are limited to one per IP address every 0.2 s.
- Every datagram the bridge sends is marked DSCP EF (IP TOS `0xB8`): the answers, the state,
  the pong, the welcome, U-frames and discovery. The camera, lidar, route and plan segments are marked
  best effort (TOS `0x00`), so a router or access point that honours DSCP (WMM) sends the rest
  first. The marks only order the queues of the robot's own network; they are no protection.

## Parameters

Defaults in the dataclasses (`dharma_bridge/core/config.py`);
[config/bridge_params.yaml](config/bridge_params.yaml) holds only the values that differ (the
key and password files). Every value is read at start except `telemetry.load_period_sec`, which
`ros2 param set` changes at once (0 stops the reads); the node also reads the shared `robot.*`
profile (limits, kinematics, frames, `driver.namespace`).

<details>
<summary><b>bridge_node</b></summary>

| Parameter                         | Default                                                                    |                                                                   |
| --------------------------------- | -------------------------------------------------------------------------- | ----------------------------------------------------------------- |
| `link.port`                       | `9870`                                                                     | UDP port                                                          |
| `link.bind_address`               | `0.0.0.0`                                                                  | address to listen on                                              |
| `link.station_address`            | `1`                                                                        | common address of this robot (1..65534)                           |
| `link.key_file`                   | `~/.dharma/bridge/key`                                                     | 32-byte key as 64 hex digits, mode 0600, required                 |
| `link.password_file`              | `~/.dharma/bridge/password`                                                | session password, mode 0600, required                             |
| `link.session_timeout_sec`        | `3.0`                                                                      | the live session ends after this silence [s]                      |
| `link.busy_window_sec`            | `3.0`                                                                      | another handheld is told busy while the driver was heard [s]      |
| `link.handshake_waiting_max`      | `8`                                                                        | handshakes kept waiting for their session open                    |
| `link.handshake_patience_sec`     | `10.0`                                                                     | how long a handshake waits [s]                                    |
| `link.discovery`                  | `true`                                                                     | answer discovery broadcasts with a beacon                         |
| `link.robot_name`                 | `''`                                                                       | name in the beacon and welcome; empty: `robot.name`               |
| `link.robot_kind`                 | `''`                                                                       | robot model the app shows; empty: none                            |
| `link.ingress_thread`             | `true`                                                                     | read datagrams on a thread as they arrive; false: the 10 ms timer |
| `drive.source`                    | `handheld`                                                                 | remote source name; must be in the mux `remote_sources`           |
| `drive.joy_timeout_sec`           | `0.3`                                                                      | one zero after this stick silence [s]                             |
| `drive.status_timeout_sec`        | `1.5`                                                                      | an older `control/status` is stale [s]                            |
| `drive.reorder_grace_sec`         | `0.25`                                                                     | late APDUs are taken this long [s]                                |
| `drive.preempt_sources`           | `[]`                                                                       | remote sources the handheld may take the robot from               |
| `drive.charge_state_topic`        | `''`                                                                       | the driver's `charge_state` ([Charging](#charging)); empty: none  |
| `telemetry.state_hz`              | `10.0`                                                                     | robot state rate [Hz]                                             |
| `telemetry.route_max_points`      | `600`                                                                      | route points sent; stop points always kept                        |
| `telemetry.load_period_sec`       | `1.0`                                                                      | computer's load in `health` read this often [s]; 0: off, >= 0.5   |
| `telemetry.load_thermal_zones`    | `cpu*`, `gpu*`, `tj*`, `x86_pkg_temp`, `soc*`, `*core*`, `center*`, `npu*` | thermal zone types `temp` is read from (fnmatch, any case)        |
| `telemetry.body_height_topic`     | `''`                                                                       | `std_msgs/Float32` body height [m] for the state; empty: none     |
| `commands.sites_dir`              | `~/dharma/map`                                                             | one directory per site (routes)                                   |
| `commands.loaded_route_file`      | `~/.dharma/last_route`                                                     | the path loader's `remember_file`, which names the loaded route   |
| `commands.follower_node`          | `path_follower_node`                                                       | node whose `speed.cruise` `nav_speed` sets                        |
| `commands.mux_node`               | `control_mux_node`                                                         | control mux whose `field.in_remote` `remote_avoidance` sets       |
| `commands.tuning_file`            | `~/.dharma/tuning.yaml`                                                    | `field_size` keeps the field's sizes here (bringup reads it)      |
| `commands.call_timeout_sec`       | `2.0`                                                                      | a service answer is awaited this long [s]                         |
| `commands.long_call_timeout_sec`  | `65.0`                                                                     | `record_tags`, the tag commands, `load_site`, `mapping_*` [s]     |
| `commands.robot_commands`         | `[]`                                                                       | driver Trigger services `robot_command` may call (by name)        |
| `commands.robot_call_timeout_sec` | `10.0`                                                                     | a `robot_command` answer of the driver is awaited this long [s]   |
| `video.host`                      | `''`                                                                       | MediaMTX address (IPv4 or host name); empty: no video, no camera  |
| `video.cameras`                   | `[]`                                                                       | camera ids the app shows, the first one by default                |
| `video.paths`                     | `[]`                                                                       | MediaMTX path of each camera, in `video.cameras` order            |
| `video.webrtc_port`               | `8889`                                                                     | MediaMTX WebRTC (WHEP) port, for the app                          |
| `video.rtsp_port`                 | `8554`                                                                     | MediaMTX RTSP port, for `ffmpeg`                                  |
| `video.user`                      | `''`                                                                       | MediaMTX read user; empty: no credentials needed                  |
| `video.password_file`             | `''`                                                                       | password of `video.user`, mode 0600; set with `video.user` only   |
| `video.jpeg_width`                | `640`                                                                      | camera frame width [px]                                           |
| `video.jpeg_quality`              | `8`                                                                        | `ffmpeg -q:v` of the camera frames (2 best, 31 smallest)          |
| `video.jpeg_max_fps`              | `10.0`                                                                     | highest camera frame rate [Hz]                                    |
| `video.ffmpeg_cpus`               | `[]`                                                                       | CPUs `ffmpeg` runs on (its affinity); empty: the bridge's         |
| `lidar.topic`                     | `perception/cloud_preview`                                                 | `sensor_msgs/PointCloud2` topic; empty: no lidar scan             |
| `lidar.hz`                        | `5.0`                                                                      | lidar scans sent at most [Hz]                                     |
| `lidar.max_points`                | `1500`                                                                     | points of a scan at most; the preview has `preview.max_points`    |
| `lidar.range_m`                   | `30.0`                                                                     | points farther from the lidar are left out [m]                    |
| `lidar.self_margin`               | `0.05`                                                                     | points inside `robot.footprint` grown by this are left out [m]    |
| `lidar_map.topic`                 | `''`                                                                       | registered cloud; empty: `/cloud_registered` with `fast_lio`      |
| `lidar_map.voxel_m`               | `0.25`                                                                     | voxel edge of the map [m]                                         |
| `lidar_map.max_points`            | `12000`                                                                    | voxels kept at most, the nearest the robot                        |
| `lidar_map.radius_m`              | `40.0`                                                                     | voxels farther from the robot are dropped [m]                     |
| `lidar_map.min_height_m`          | `0.1`                                                                      | lower above the floor under the robot: left out [m]               |
| `lidar_map.max_height_m`          | `2.0`                                                                      | higher above the floor under the robot: left out [m]              |
| `lidar_map.integrate_hz`          | `1.0`                                                                      | clouds added to the map at most [Hz]                              |
| `lidar_map.period_sec`            | `2.0`                                                                      | the whole map is sent this often while it changes [s]             |
| `field_view.topic`                | `control/field_view`                                                       | JSON field view of control_mux_node; empty: no field layer        |
| `side_camera.status_topic`        | `''`                                                                       | side-camera node's JSON status; empty: no state `side_camera`     |
| `side_camera.obstacles_topic`     | `''`                                                                       | its obstacles (PointCloud2); empty: no `side_camera` layer        |
| `docking.status_timeout_sec`      | `3.0`                                                                      | the state's `docking` is left out when older [s]                  |
| `docking.pose_max_age_sec`        | `1.0`                                                                      | `mark_dock` refuses an older map pose [s]                         |
| `docking.patrol_settle_sec`       | `6.0`                                                                      | `dock_patrol`: off the dock this long before the route [s]        |
| `docking.patrol_wait_sec`         | `60.0`                                                                     | `dock_patrol`: a wait without an end of its own, an answer [s]    |

</details>

## Launch

```bash
ros2 launch dharma_bridge bridge.launch.py robot_params:=<robot.yaml> params_file:=<bridge.yaml>
```

Parameters are applied as `[config/bridge_params.yaml, robot_params, params_file,
{non-empty arguments}]`, as in every Dharma package. Arguments: `params_file`, `robot_params`,
`use_sim_time`, `log_level` (`info`). The node respawns (Humble and Jazzy).

The defaults key the node's section `/**/bridge_node`, so the launch file works inside a
`PushRosNamespace` group: the node then runs as `/<namespace>/bridge_node` and still reads them
(on Foxy, which matches only `/**` and the full name, the launch file hands the node a copy of
every file). rcl keeps one section per name across the files (defaults, then `robot_params`,
then `params_file`), a later file's values laid over the earlier ones of the same name, and
applies the sections that match the node in the order their names first appear. The defaults
name an empty `/**` first and `/**/bridge_node` second, so on Foxy, Humble and Jazzy the order
is fixed whatever the file order: `/**`, then `/**/bridge_node`, then the node's full name
(`/bridge_node`, `/robot1/bridge_node`; the bare `bridge_node` is the full name at the root and
matches nothing in a namespace). A later section wins; for the same section the later file wins.
So:

- To override a default, write it under the node's full name. That beats every other section in
  any file, and in `params_file` it beats `robot_params`.
- A `/**/bridge_node` entry beats the defaults and `/**`, but loses to the node's full or bare
  name in any file, an earlier one too.
- A `/**` entry (the robot profile) never changes a value that the defaults or a node section
  set; it only adds the values they leave out (`robot.*`).

The set launch arguments win over every file. On Foxy, one file must not name the node both as
`/**/bridge_node` and by its full name: the launch stops with an error.

## Build

Needs [`dharma_utils`](../../core/dharma_utils) and
[`dharma_interfaces`](../../core/dharma_interfaces), in the same
workspace.

```bash
cd Dharma                          # the hub workspace: the stack is in src/dharma
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to dharma_bridge
colcon test --packages-select dharma_bridge
```

The camera frames need `ffmpeg` on the robot computer (`sudo apt install ffmpeg`), which no ROS
package provides; without it they fail (logged) and the rest of the bridge runs on.

Code: `dharma_bridge/core/` is pure Python (the protocol codec, the session and the policies),
the node is a thin `DharmaNode` wrapper.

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
[health](../dharma_health) ·
[console](../dharma_console) ·
[bringup](../dharma_bringup) ·
**bridge** ·
[rviz](../../tools/dharma_rviz) ·
[sim](../../tools/dharma_sim).

A robot runs a Dharma release (a checkout of a hub tag) with its own config folder
and passes its robot and site values in its own parameter files, on top of the package defaults
in `config/`. Releases follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_bridge is released under the [Apache License 2.0](LICENSE).
