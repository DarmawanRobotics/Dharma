# Changelog

All notable changes to dharma_bridge. Format: [Keep a Changelog](https://keepachangelog.com), versions
follow [SemVer](https://semver.org).

## [Unreleased]

### Added

- `features`: `retreat.after_sec` (0.5..5 s), how long the robot stands still in an emergency
  before it backs away, set from the app and kept in the tuning file.

- `features`: the app reads, sets or resets `make_room` (`enabled`, `pre_turn_distance`
  0..0.3 m, `max_distance` 0.2..1 m) and `retreat` (`enabled`, `distance` 0.1..0.5 m,
  `max_angle_deg` 0..75) of the path follower and the side camera's `enabled` (shadow mode
  only; `"mode": "brake"` is refused), live, kept in `commands.tuning_file` like `field_size`.
  Every answer carries every feature, `"available": false` for one whose node or parameters
  are missing, and `saved` after a change or reset. `make_room` and `retreat` changes are
  refused while a route runs (`not while the robot drives: stop first`). The welcome lists
  `features` only while one of them is available (README, Features; the app's brief
  `docs/briefs/s10-features.md`).
- State `body_height` (m, 0.001) from `telemetry.body_height_topic` (`std_msgs/Float32`, the
  S10's `/s10/height`) and `side_camera` `{state, fps: [left, right], obstacles, mode: "shadow"}`
  from `side_camera.status_topic` (the side-camera node's JSON status; none for 3 s: `down`).
  Like `tags`, not in every state: once a second, and at once when the height moves by more than
  0.01 m or the side camera's `state` changes. Both topics empty by default: no field.
- Layer `side_camera` from `side_camera.obstacles_topic` (PointCloud2 x, y, z, near in the base
  frame): listed in the welcome's `layers` only with the topic, wanted by the stream selection's
  `side_camera`, sent on its own stream `M_SC_NA_1` (type 8) as `{"layer": "side_camera", "points": [[x, y], ...],
  "near": [...]}`, at most 200 points spread evenly, rounded to 0.01, at most 2 Hz; the state's
  `layers.side_camera` says `off`, `ok` or `waiting` (README, Streams; the app's brief
  `docs/briefs/s10-features.md`).
- `record_tag {name, id, size, role?, replace?, family?}`,
  `edit_tag {name, to?, id?, size?, role?, family?}` and `delete_tag {name}`: the operator's
  tags of the active site, by name (README, Tags; the app's brief `docs/briefs/tag-record.md`).
  `record_tag` declares the tag (`site/declare_tag`, AprilTag `tag36h11`), then records it
  (`localization/record_tag`) and answers with the saved tag
  `{name, frame, id, family, size, role, surveyed, x, y, z, yaw, site}`; a failed recording
  keeps the declaration and says so (`record_tag` again records it). `replace` declares an
  existing name anew without its pose, also with the same id and size: a surveyed tag that
  localizes the robot is refused as circular (the answer says how to survey it anew) until its
  pose is cleared and the robot is localized again. Refused before any call: the args' rules, a
  site change or a recording running, no site status or no active site, not localized,
  localization uncertain, a site that has 50 tags (for a new name), and an id, dock role or name
  that the tags of `site/tags` already hold. `record_tag` holds the busy rule like
  `record_tags` and answers within `commands.long_call_timeout_sec`: its two calls share it, and
  `localization/record_tag` gets what is left (`timeout_sec`) and fits its wait into it.
  `edit_tag` and `delete_tag` await the site manager as long; their answers carry the `site`.
  A tag's name in a message survives the path cleaning (`Lt2 /Lobby`).
- State `tags`: the active site's tags from `site/tags`, by name (at most 50):
  `[{name, frame, id, family, size, role, surveyed, x, y, yaw}]`, the map pose only while
  surveyed. The state carries it when it changes (3 states in a row) and every second, not in
  every state: a state without it leaves the list as it was. Not sent before `site/tags` is
  heard.
- `field_size {margin, remote_margin, lateral_margin, yaw_margin}`: the app reads or sets the
  protective field's sizes; they are kept in `commands.tuning_file` (`~/.dharma/tuning.yaml`),
  which dharma_bringup reads at start. `{"reset": true}` removes them.
- Path controllers: the welcome and the state carry `controllers` (what the robot can run) and
  `controller` (the one driving routes), from the follower's `navigation/controller`; a
  controller with a status of its own adds it under its name (e.g.
  `neupan: {solve_ms, min_distance, ok, lane}`), and `path_shift: {active, offset, target, limit}`
  tells whether path shift passes obstacles on the loaded route, its committed and target offset
  (m, +left of the route) and its limit. `set_controller {name}` sets the follower's
  `controller`, refused without a name, without a follower, for a name the robot does not offer
  and while a route runs.
- Controller plan stream `M_NP_NA_1` (type 7): float32 LE x, y pairs (map frame) of
  `navigation/controller_plan`, at most 10 Hz while a route runs; an empty frame clears it.
- A patrol that starts and ends on the dock: the new command `dock_patrol {}`, offered with the
  docking commands. On the dock (`docking` `docked`, or `charge_state` `charging`) it calls
  `docking/undock`, waits until the robot stands off the dock for `docking.patrol_settle_sec` (6 s,
  past the S10 driver's 5 s hands-off) with a fresh `control/status`, AUTO and localization, gives
  the follower the loaded route again (`navigation/set_path` with the route of
  `navigation/waypoints`, then `navigation/resume` and `navigation/start`) and, once the route
  reaches `GOAL_REACHED` (a loop route after its last lap), calls `docking/dock`; off the dock it
  starts with the route. It answers "running", then after its first call
  (`dock patrol started: leaving the dock`, `dock patrol started: the route runs, then docking`, or
  why it failed). Refused before anything moves, with the reason: a dock patrol runs, no fresh
  `docking/status`, e-stop, REMOTE, no active site, no charging point (`site/status`), mapping, not
  localized, docking under way, the robot's charge task off the dock, no route, a route runs, a
  critical battery, the route guard of `nav_start`, a site change. `estop` (the driver's
  `emergency_stop` and any e-stop in `control/status` too) ends it at once, `failed`, with nothing
  after it and the route stopped; `nav_stop` and `dock_cancel` end it, `cancelled`, stopping the
  route and cancelling docking; a call in flight at the end makes no further call (`Chain.cut`) and
  is undone when it succeeds. It runs on without the session (a lost link drops only its answer).
  While it runs `nav_start` is refused and the busy rule holds the site
  (`a dock patrol is running: nav_stop ends it`). The state carries
  `dock_patrol: {phase, message, route}` (`undocking`, `starting`, `patrolling`, `returning`,
  `docking`, then `docked`, `failed` or `cancelled`) from the first dock patrol on. New parameters
  `docking.patrol_settle_sec` and `docking.patrol_wait_sec` (60 s: a wait without an end of its
  own, and the dock patrol's calls). A bridge restart ends a dock patrol.
- Two layers for the app besides the live scan, each wanted by the stream selection
  (`map`, `field`; off without a session) and listed in the welcome's new `layers` (`lidar`,
  `map`, `field`, those this robot has). The state's new `layers` reports
  `{lidar, map, field}`, each with `state` `off`, `ok`, `waiting` or `unavailable` (the map
  also `points`, `voxel` and a `reason`).
  - **Lidar map** (`M_LM_NA_1`, type 5): `lidar_map.topic` (empty: FAST-LIO's
    `/cloud_registered` when `robot.odometry.method` is `fast_lio`, else no map) added at most
    `lidar_map.integrate_hz` (1) times a second into a voxel map in `odom`
    (`lidar_map.voxel_m` 0.25 m; `lidar_map.min_height_m` 0.1 to `max_height_m` 2.0 above the
    floor under the robot; within `lidar_map.radius_m` 40 m, the nearest
    `lidar_map.max_points` 12000). Every `lidar_map.period_sec` (2 s) the whole map goes out as
    int16 cm x, y, z in the map frame with `map <- odom` of that moment (an unchanged map every
    fifth period only); `odometry/restarted` clears it. 0.9 ms to add a cloud, 0.25 ms to send
    (desktop), at most 72 KB a frame.
  - **Field view** (`M_FV_NA_1`, type 6): control_mux_node's `control/field_view` JSON
    (`field_view.topic`), forwarded as it is.
- Sites: seven new commands, always in the welcome's `commands`, every answer one line without
  a path (a message of the stack is passed on as its first line, each path cut to its last
  part). `list_sites` answers `<n> sites` and `[{site, active, map, mapped, routes, dock}]`.
  `load_site {site, origin}` answers "running", calls `site/load` and, with `origin` true (the
  robot was switched on at the site's start point), `localization/assume_origin`: positive
  `loaded <site>`, `loaded <site>, localized at its start point` or
  `loaded <site>, not localized: <why>`, with `data: {site, localized}`.
  `mapping_start {site, reset}` answers "running" and calls `mapping/start` (another existing
  site only with `reset`); both are awaited `commands.long_call_timeout_sec`. `mapping_save`
  and `mapping_stop {save}` call `mapping/save` and `mapping/stop` (a failed save stops
  nothing), awaited `commands.long_call_timeout_sec` too, which a stop's save and stop share.
  `rename_site {site, to}` renames a site that is not the active one, never over another;
  `delete_site {site}` moves one into the robot's trash, `<sites_dir>/.deleted/<site>` (`-1`,
  `-2`, ... when taken). `load_site`, `mapping_start`, `rename_site` and `delete_site` are
  refused while the robot is busy, the first match answering: a route runs, a route is being
  recorded, docking (every `docking/status` phase from `going` to `undocking`, `docked` too;
  `control/status`'s docking source while `docking/status` is not heard) or the robot's charge
  task, a site is mapped, a site change of this bridge runs, `record_tags` runs. A site change
  or `record_tags` whose session ended runs on unanswered and holds until it ends.
  `list_routes {site}` and `route_info {file, site}` read another site's routes, and
  `list_sites` every site, outside the bridge's lock; `load_route`, `delete_route` and
  `rename_route` refuse another site and, with `record_start` and `record_tags`, a running site
  change. After a site change, or a new map of the active site, `nav_start` and `nav_resume`
  are refused (`the loaded route is not of <site>: load one of its routes first`) until a route
  is loaded again (`navigation/waypoints`) and the route the path loader remembers in
  `commands.loaded_route_file` is a file of the active site: the follower keeps its route over
  a site change, also one the bridge never sees (`navigation/set_path`: docking, the planner).
  The state carries `site` (`""` before `site/status`) and, while the active site is mapped,
  `mapping: {site, scans, rejected, area}` from `mapping/status`.
- The robot's own charge task: the parameter `drive.charge_state_topic` (string, default `''`:
  not read; relative names are under `robot.driver.namespace`) names the driver's latched
  `charge_state`. While it is not `idle` the bridge stands down: sticks are dropped,
  `navigation/pause` is called once when the task begins (with or without a session),
  `nav_start` and `nav_resume` are refused (`the robot's charge task runs (<state>)`), the
  state's `field` is `off`, and the new state field `charge` names the task. `estop` then also
  calls `<robot.driver.namespace>/emergency_stop` after Dharma's e-stop and answers with its
  result (the driver forwards nothing during the task, zeros neither). The log says when a task
  begins and ends.
- Docking commands for the app's charging point: `mark_dock` stores the robot's map pose as the
  active site's charging point (`site/set_charging_point`; positive `charging point set` with
  `data: {x, y, yaw}`; refused without an active site, while not localized, while docking
  reports the robot on or at the dock (its program runs, docked, leaving, or a `charge_state`
  other than `idle`; also the bridge's own `charge_state` of `drive.charge_state_topic`: the
  point is the pose in front of the dock) or without a map pose
  younger than `docking.pose_max_age_sec`), `dock_start`, `dock_stop` and `dock_cancel` call
  `docking/dock`, `docking/undock` and `docking/cancel` and answer with docking_node's result.
  The four are offered only once `docking/status` was heard. The state carries
  `docking: {state, message, charging}` (`idle`, `going`, `aligning`, `program`, `docked`,
  `undocking`, `failed`; a tag docking's phases folded in) while `docking/status` is younger
  than `docking.status_timeout_sec` (3 s). New parameters `docking.status_timeout_sec` and
  `docking.pose_max_age_sec`.
- Robot commands: the parameter `commands.robot_commands` (string array, default `[]`) lists the
  robot driver's own `std_srvs/Trigger` services (`stand_up`, `sit_down`, gaits, ...), sent in
  the welcome as `robot_commands`. The new command `robot_command {name}` calls
  `<robot.driver.namespace>/<name>` for a listed name only (`not a robot command: <name>`
  otherwise) and answers with the service's `success` and `message`, `data: {name}` when
  positive; `commands.robot_call_timeout_sec` (10 s) bounds the call. `robot_command` is offered
  only while the list is not empty. A name must be one ROS name, listed once, or the node does
  not start. A listed `emergency_stop` first requests Dharma's own e-stop as `estop` does
  (unanswered), then calls the driver, and is accepted while `control/status` is stale; its
  client is made at start (also when only `drive.charge_state_topic` is set).
- Video and lidar for the app. With `video.host` set, the welcome lists the cameras
  (`video.cameras`) and gives MediaMTX's WebRTC address of each (`video`: `host`, `port`, `path`,
  `paths`, and `"auth": "none"` or `user` and `token` from `video.password_file`, mode 0600);
  without it, no camera and no `video`. The session open's `streams` and the stream selection
  `C_SS_NA_1` choose what the session gets: camera frames (`M_CF_NA_1`, JPEGs of the chosen camera
  from one `ffmpeg` that runs only while they are wanted, restarted with a back-off of 1 s doubling
  to 30 s when it fails) and the lidar scan (`M_LS_NA_1`, at most `lidar.max_points` points of
  `lidar.topic` as int16 centimetres in `robot.frames.base`, at most `lidar.hz`; subscribed only
  while wanted; the robot's own points inside `robot.footprint` grown by `lidar.self_margin`,
  0.05 m, left out as perception's self filter does: no wheels or LiDAR guards in the app). New parameters `video.*` and `lidar.*`; a new session wants nothing until it asks.
  The camera frames need `ffmpeg` on the robot computer; the package now depends on
  `python3-numpy`.
- REMOTE obstacle avoidance per session: the new command `remote_avoidance {on}` reads
  `field.in_remote` of the control mux (`<commands.mux_node>/get_parameters`), sets it
  (`set_parameters`) and answers `remote obstacle avoidance on` or `off` with `data: {on}`. An
  `on` that is not `true` or `false` is refused before any call
  (`remote_avoidance needs args.on (true or false)`); a missing mux, no answer or a refused set
  is negative. It is always in the welcome's `commands` and, like the other commands, needs a
  fresh `control/status`. Switching off is logged at WARN. When the session ends or the node
  stops, the bridge sets the value from before the session's first change back (fire and
  forget) and logs `remote obstacle avoidance restored`; a session that changed nothing changes
  nothing. The new parameter `commands.mux_node` (default `control_mux_node`) names the mux.
- The robot computer's load in the state, which DharmaController reads but never got:
  `health` now carries `cpu` (% busy of all cores since the previous read), `ram` (% used,
  `MemTotal` - `MemAvailable`), `ram_used` and `ram_total` (GB), `temp` (the hottest thermal
  zone of the computer itself, °C) and `gpu` (% busy from a `/sys/class/devfreq/*gpu*/load`
  reading `NN@<freq>Hz`, the RK3588's Mali), each rounded to 0.1, the keys the app's
  `SystemLoad` reads. The bridge reads `/proc/stat`, `/proc/meminfo` and `/sys` itself, no
  subprocess and no new dependency, every `telemetry.load_period_sec` (new, default 1 s, 0: off,
  else at least 0.5 s) while a session is live. It opens the files once at start and reads them
  again from their start: about 0.5 ms per read on the S10 Pro's RK3588 at 86 % CPU. `temp`
  reads only the zones whose type matches the new `telemetry.load_thermal_zones` (fnmatch, any
  case; chosen once at start and named in `bridge ready`), by default the CPU, GPU, Tj and x86
  package types of dharma_health and the seven sensors of the RK3588. A zone of another type is
  left out: a Jetson's PMIC-Die reads 100 °C whatever the heat, and a Wi-Fi card's zone is not
  the computer's and slow (on an Intel PC a read takes 2.7 ms with it, 0.5 ms without). A
  figure that cannot be read is left out (never NaN): `cpu` until the second read of a session,
  `gpu` without such a GPU, a zone below -40 or above 150 °C. `telemetry.load_period_sec` is the
  bridge's only live parameter: `ros2 param set` changes it at once.
- Deleting a route: the new command `delete_route {file}` moves a route of the active site to
  `<site>/routes/.deleted/<file>` by one rename, never a copy (a name already there gets `-1`,
  `-2`, ... before `.csv`), so it can be restored by hand, and answers `deleted <file>` with
  `data: {file}`; `list_routes` never lists `.deleted`. Refused before anything moves, in one
  line without a path: a `file` that is not a route name, no active site, a missing route
  (`no route <file> in <site>`), the route this bridge is recording and the loaded route,
  whether navigation drives it or not. The loaded route is the one the path loader remembers in
  the file that the new parameter `commands.loaded_route_file` names (default
  `~/.dharma/last_route`, the path loader's `remember_file`), else the route the bridge loaded
  last. The path loader writes that file only once a route is loaded, so a route that this
  bridge's `load_route` is loading is refused too (`<file> is being loaded: wait for load_route`)
  and, after a call that got no answer, until a later `load_route` has loaded a route
  (`<file> may still be loading: load another route first`). It is always in the welcome's
  `commands`, like the other route commands.
- Renaming a route: the new command `rename_route {file, to}` gives a route of the active site
  the name `<to>.csv` (`to` is 1-48 of `a-z`, `0-9`, `_` and `-`; a trailing `.csv` is taken)
  and answers `renamed <file> to <new file>` with `data: {file}`, the new file; the route keeps
  its time, so its place in `list_routes`. It never replaces a file, not even one made while it
  runs: a hard link and an unlink, or `renameat2` with `RENAME_NOREPLACE` where the file system
  has no hard links. Refused before anything is renamed, in one line without a path: a `file`
  that is not a route name, a `to` that is not a name
  (`to must be a route name: 1-48 of a-z, 0-9, _ and -, first a-z or 0-9`), the same name, no
  active site, a missing route (`no route <file> in <site>`), a name another file holds
  (`<new file> already exists`), and, as `file` or as the new name, the route this bridge is
  recording, the loaded route, whether navigation drives it or not, a route that a
  `load_route` of this bridge is still loading (`<file> is being loaded: wait for load_route`)
  and, after a call that got no answer, until a later `load_route` has loaded a route
  (`<file> may still be loading: load another route first`). The loaded route is the one the path
  loader remembers in `commands.loaded_route_file`, as for `delete_route` (a file that cannot be
  read or holds no path names none), else the route the bridge loaded last in this site. It is
  always in the welcome's `commands`, like the other route commands.
- The ingress thread (`link.ingress_thread`, default true, read at start): the socket is read as
  datagrams arrive (`poll`, kernel receive times from `SO_TIMESTAMPNS`), no longer every 10 ms.
  Of each batch the thread handles every `estop` first, then the newest joystick ASDU (the older
  ones of the batch are dropped), then the test ASDUs, and sends their answers at once.
  Everything else goes to the executor in arrival order; after a session change or an
  `estop_release` everything waits its turn, so a release or a session end never undoes a newer
  STOP. The thread creates no ROS entity and calls no service: the driver's `emergency_stop` (a
  listed `robot_command`) and, while the robot's charge task runs, `estop` (which calls it then)
  wait their turn on the executor too, and the sticks after them wait for their hold. The 10 ms
  timer keeps the session timeouts, the single zero after the sticks and the running commands,
  and reads the socket itself with `link.ingress_thread: false` or after the thread failed
  (logged as an error). One lock guards the session; the clock is read after taking it, so a
  deadman zero never follows a fresh stick. The bridge logs
  `ingress n= recv_to_publish_us ... pauses= ... lock_wait_us p99=` every 10 s while datagrams
  arrive (a silence of the sticks longer than `drive.joy_timeout_sec` is a pause, not a gap) and
  `estop id= recv_ns= recv_to_request_us= copies=` 1 s after each STOP. While the thread runs
  the GIL switch interval is 0.5 ms; with `link.ingress_thread: false` it stays Python's 5 ms.
- The STOP hold: after `estop` (or a listed `robot_command` `emergency_stop`) every stick that
  would be forwarded is published as zero, never dropped, until `control/status` shows the
  e-stop, the session ends, or `estop_release` answers `e-stop was not engaged`. It has no
  timeout: a negative answer (`e-stop not confirmed by control/status`) keeps it.
- `video.ffmpeg_cpus` (integer list, default `[]`, read at start): the CPUs `ffmpeg` runs on,
  set right after its start next to its nice value; a CPU the computer does not have is logged
  at start. A bridge pinned to one core no longer shares it with `ffmpeg`.
- The docked pose commands: `record_dock_pose` calls `localization/record_dock_pose` (with the
  robot resting on its charging pile, its map pose becomes the active site's docked pose;
  awaited `commands.long_call_timeout_sec`) and `clear_dock_pose` calls `site/clear_dock_pose`.
  Both take no arguments, answer with the service's result and are offered in the welcome only
  while `localization/record_dock_pose` exists (localization with `dock.enabled`); like
  `record_tags` they are refused while a site change of this bridge runs.

### Changed

- The busy rule's refusal during a tag recording reads
  `tags are being recorded: wait for the recording` (it holds for `record_tag` too).
- Every datagram leaves marked DSCP EF (IP TOS `0xB8`, the socket's default) except the camera,
  lidar and route segments, which are marked best effort (TOS `0x00`) one by one.
- A session keeps one ChaCha20-Poly1305 per direction instead of making one for every datagram;
  the bytes are the same (the protocol v2 vectors pass unchanged).
- The state, the camera frames, the lidar scan and the route are built outside the lock and sent
  one datagram per hold of it; between two holds the loop gives way to a waiting ingress thread
  (Python's lock alone would let the loop take it again first). `list_routes` and `route_info`
  read their files and fit their answers outside the lock; a session that replaced the asking
  one meanwhile gets neither their answers nor the rest of a route. A STOP that arrives
  meanwhile waits for one segment, not for a whole JPEG or route.
- The camera `ffmpeg` decodes cheaply for the fallback view, without the deblocking filter and
  with the decoder's shortcuts (`-skip_loop_filter all -flags2 fast`), and scales with
  `fast_bilinear`: 42 % instead of 51 % of an A55 core per stream on the S10 Pro, for slightly
  blockier frames.
- `lidar.topic` defaults to `perception/cloud_preview` (was empty: no lidar scans), the cloud
  dharma_perception's lidar_sector_node republishes thinned to its `preview.max_points` (4000)
  points, in the LiDAR's frame. The app's lidar view stays the same (`lidar.max_points` points in
  `robot.frames.base`, the self filter of `robot.footprint` and `lidar.self_margin`,
  `lidar.range_m`), works with any LiDAR perception reads, and the bridge no longer takes the
  whole cloud while the app shows the lidar: on the S10 2.5 MB at 10 Hz, 3.9 to 4.3 % of a desktop
  core against 0.5 to 0.7 % with the preview (synthetic cloud of the S10's size). A scan never
  has more points than the preview: a `lidar.max_points` above `preview.max_points` needs
  `preview.max_points` raised with it. Migration: a robot folder that sets `lidar.topic` to its
  LiDAR (the S10's `/LIDAR/POINTS`) drops it; one that wants no lidar view sets
  `lidar.topic: ''`. Needs dharma_perception with the preview.
- The state's `localization` says `Dock` for the source `dock` (the robot on its charging pile),
  `Dock origin` for `dock_origin` (the map started on the pile, apart from `origin`: map = odom)
  and `Carried over` for `carried_over` (the pose kept over a driver restart), as it says
  `Pose Estimate` for `pose_estimate`; the app shows them as other until it knows them.
- The state's `loc_msg` is localization's status message, as `nav_msg` is navigation's: why the
  robot is not localized (dock it, or set a pose estimate), what the start waits for, a refused
  fix on the pile.
- `charge` and the stand-down know `line_charging` (charging by cable, the Driver Contract's
  word since s10_ros2 reports it): a charge task like the others.

### Fixed

- A robot command sent by its own name (`{"name": "stand_up"}`, as DharmaController sends the
  welcome's `robot_commands`) answered `unknown command`, so no stand, sit or gait button of the
  app worked: a listed name is now the same as `robot_command {name}` (a bridge command of the
  same name stays the bridge's), `emergency_stop` included.
- A `file` that ends in a line break (`"a\n.csv"`) was a route name: `route_info` and
  `load_route` took it, and their refusals ran over two lines. dharma_utils `valid_name` now
  matches the whole name, so it is refused as any other bad name, and `list_routes` does not
  list such a file.

## [0.4.0] - 2026-12-08

### Changed

- README: Build describes the code layout (pure `core/`, thin `DharmaNode` wrappers), moved from
  the removed `docs/README.md`.
- The short `docs/README.md` is removed: it repeated this README, whose header no longer links it.

### Fixed

- A handshake that arrives after the live session went silent now reports that
  session's timeout. Before, the end was lost: no zero command was sent, the running commands
  were not reset and "session ended" was never logged.

## [0.3.0] - 2026-12-07

### Fixed

- The bridge runs under a namespace: `config/bridge_params.yaml` keys its node section
  `/**/bridge_node`, after an empty `/**` section that comes first on purpose, and
  `bridge.launch.py` passes the namespace `PushRosNamespace` set to
  `dharma_utils.ros.launch.parameters`, so a node launched as `/<namespace>/bridge_node` reads
  the defaults (the key and password files) on Foxy, Humble and Jazzy (on Foxy through a copy of
  each file for the node). Before, a node in a namespace got none of them and refused to start.
  The set launch arguments now go under the node's full name (`/bridge_node`). An override
  belongs under the node's full name (`/robot1/bridge_node`; the bare name at the root), which
  beats `/**/bridge_node` and `/**` in any file. Tools that read the defaults by section name
  must use the `/**/bridge_node` key. On Foxy, a file that names the node both as
  `/**/bridge_node` and by its full name in the namespace stops the launch.

## [0.2.0] - 2026-12-06

First release.

### Added

- Package skeleton: manifests, the shared Dharma tooling (ruff, prettier, pre-commit, CI on
  Foxy, Humble and Jazzy) and the style test.
- Protocol v2 codec in `core/` (no ROS): constants (`types.py`), the 16-byte APCI with the
  counter bound, the ASDU with an exact length, and the elements (three float32, the test time,
  JSON objects with a size limit, stream segments). Tested against the app's test vectors, copied
  to `test/vectors/protocol_v2.json` with their origin and a pinned SHA-256.
- `core/crypto.py`: X25519 and ChaCha20-Poly1305 from pyca `cryptography` (rosdep key
  `python3-cryptography`), SHA-256, HMAC and Noise's HKDF from the standard library. A shared
  secret of all zero bytes (a point of low order) gives no secret. Checked with the RFC 7748
  and RFC 8439 vectors.
- `core/noise.py`: the `Noise_NNpsk0_25519_ChaChaPoly_SHA256` responder with the prologue
  `pashupati-teleop-v2` plus the 16 APCI bytes of the request, and an initiator for tests. It
  answers the vectors' request with their answer and keys; another key, another session number,
  a changed byte or a point of low order gives no answer.
- `core/replay.py` and `core/channel.py`: the sealed transport of one session. The nonce is the
  APCI counter and the associated data the 16 APCI bytes; a received APDU is taken when its
  session matches, its counter is fresh in a 1,024-counter window and its tag opens, and only
  then marked. Sending stops with an error before the counter reaches 2^63.
- `core/link.py`: the robot's end of the session, without sockets. A handshake that
  authenticates makes a waiting channel (at most 8, 10 s each, the same request gets the same
  answer); another key or version gets the unsealed reject. A channel becomes the live session
  only with a session open carrying the password (compared in constant time); a wrong one is
  `denied`, another IP address while the driver was heard in the last 3 s is `busy`, the same IP
  address replaces its session. The live session ends after 3 s without an authentic APDU, on a
  STOPDT act, or when the node ends it. ASDUs for another station are dropped (logged as refused)
  and do not keep the session alive; only activations are taken. New key agreements are limited to one
  per IP address every 0.2 s. An APDU below the highest counter is taken only while the first
  higher counter is younger than 0.25 s, so a held-back command does not stay valid for 1,024
  counters.
- `core/key.py`: the key as 64 hex digits, spaces and colons allowed.
- `core/handheld.py`: a minimal handheld built from `core/` for the tests and tools.
- `core/commands.py`: named commands (an integer id, a name, an object of arguments), their
  confirmation and termination in the vectors' bytes, and a ledger of 200 answers per session.
  A repeat of a running id is answered "running" again instead of running it twice; a finished
  id gets its cached answer.
- `core/drive.py`: the stick gate. A stick is forwarded only with a live session, a
  `control/status` younger than 1.5 s, mode REMOTE with this bridge's source and no e-stop; only
  when its counter is above the last forwarded one; clamped to the robot's limits, a value that
  is not finite becoming zero. One command per stick and a single zero 0.3 s after the last;
  never a held value from a timer.
- `core/state.py`: the state, welcome and beacon JSON from plain snapshots. `mode` is `remote`
  only while this bridge's source drives; `remote_source`, `armed` and `estop_reasons` are added
  for a later app. A blind protective field is shown as `stale` (the app has no word for it and
  would show an unknown word as `off`). The bridge's own problems lead `health.issues`. The
  welcome offers no `video`.
- `core/streams.py`: one frame counter per robot, segment ASDUs and the route JSON, thinned to
  a maximum with every stop point kept.
- `core/config.py`: the parameters of the node in four sections (`link`, `drive`, `telemetry`,
  `commands`). The key and the password are named by `link.key_file` and `link.password_file`,
  never given as values; every value is read at start only.
- `bridge_node`: one non-blocking UDP socket drained every 10 ms, discovery
  beacons, v1 `hello` answered `denied` (at most once per second and address), handshakes and
  the session, the test echo, and the robot state at 10 Hz from `control/status`,
  `navigation/status`, `localization/status`, `health/status`, `odometry/trip`, `battery`,
  `cmd_vel` and TF. An unknown command fails with `unknown command`. The node refuses to start
  without the key file and the password file, or when either is readable by group or others
  (`core/secrets.py`). On shutdown it sends a STOPDT act.
- `launch/bridge.launch.py` (arguments `params_file`, `robot_params`, `use_sim_time`,
  `log_level`), `config/bridge_params.yaml`, the console entry point (`dharma.console`), and
  node tests against a fake stack and a handheld socket (`test/ros`).
- **Safety:** the `estop` command, accepted in any mode and with a stale `control/status`. It
  publishes one zero for the bridge's source and the reason `<drive.source>` on
  `control/estop_request` at once, calls `control/estop/engage` when `control/status` does not
  report the e-stop within 0.2 s, and answers positive only once `control/status.estop` is true
  (negative after 1 s). Not tried on a robot yet.
- **Safety:** `set_mode` and the joystick. Entering REMOTE calls `navigation/pause` first (when
  it exists), then `control/set_mode` with the bridge's source; leaving it publishes one zero,
  then sets `auto`. Both are refused while another remote source drives, unless it is listed in
  `drive.preempt_sources`. Sticks pass the gate of `core/drive.py`, one command each and one zero
  0.3 s after the last. When the session ends the bridge publishes one zero and leaves the mode
  as it is (AUTO stays AUTO, REMOTE stays REMOTE, no e-stop). Every command except `estop` is
  refused while `control/status` is missing or stale. Not tried on a robot yet.
- **Safety:** `estop_release`, for the bridge's own e-stop only. `control/estop/release` is
  called only when every reason in `control/status` is the bridge's source; any other reason
  (RViz, health, an internal error, the engage service, the hardware e-stop) refuses it. Not
  tried on a robot yet.
- Navigation commands `nav_start`, `nav_stop`, `nav_pause`, `nav_resume` (the
  `navigation/*` services) and `nav_speed`, which sets `speed.cruise` of the path follower
  inside the range the state reports. The state's `speed` is read from the follower once a
  second.
- Route commands `record_start`, `record_stop`, `mark_stop` (the `route/*` services),
  `list_routes` and `route_info` (read from `<commands.sites_dir>/<site>/routes/` of the site
  that `site/status` names), `load_route` (a route name only, loaded through
  `navigation/load_path`) and `get_route`. The state's `recording` is tracked by the bridge. The
  route stream is sent from `navigation/waypoints` to a new session and on every change.
- Commands `localize` (`localization/start`), `record_tags` (`localization/record_tags`,
  awaited `commands.long_call_timeout_sec`, 65 s) and `trip_reset` (`odometry/trip_reset`,
  offered only while `odometry/trip` is received).
- The state's `docking_source`: the docking source while docking drives the robot in AUTO
  (empty otherwise), from the new `docking_source` of `control/status`, for a later app.

### Fixed

- **Safety:** an `estop` whose session ends within 0.2 s (STOPDT, or an app restart that
  replaces the session) still calls `control/estop/engage` when `control/status` does not report
  the e-stop. The session end dropped the running e-stop, so it rested on the single
  `control/estop_request` message alone.
- A command whose handler or poll raises is answered `internal error` and its poll ends. Before,
  the app waited for an answer that never came, and a job that raised on every poll stayed in
  the list for good.
- The single zero after the sticks stop is published before the commands are polled, so a
  command that raises no longer skips it and leaves it to the mux watchdog.
- `route_info` of a route whose stop points alone do not fit in one answer fails with
  `route too large for one answer` instead of raising while it encodes the answer.
- With no `control/status` yet, the state has the same keys as with one (`field` is `stale`,
  `estop_reasons` is empty) and the new `control` field says `unknown`; it is `ok` or `stale`
  otherwise. Before, the app read `estop: false` with nothing to tell it the e-stop state was
  unknown. The discovery beacon now treats a stale `control/status` like a missing one (`auto`).
