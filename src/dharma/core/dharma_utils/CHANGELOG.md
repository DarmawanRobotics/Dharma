# Changelog

All notable changes to dharma_utils. Format: [Keep a Changelog](https://keepachangelog.com),
versions follow [SemVer](https://semver.org).

## [Unreleased]

### Added

- `robot.limits.turn_forward_left`, `turn_forward_right`, `turn_lateral_left`,
  `turn_lateral_right` (m/s) and `turn_settle_time` (s), 0 by default, and
  `Limits.turn_creep(direction)`: the creep of a body turning in place. The shorter docs of
  `turn_drift` and `turn_front_clearance` say the same. `rotation_room(..., centres, ahead)`
  turns the body and its parts about each centre and keeps the least room, grown `ahead`. New
  `dharma_utils.safety.turn`: `turn_creep(limits, direction, rate)` gives centres sampled from
  `base_link` to the full one, the creep over `max(|rate|, MIN_TURN_RATE)` (a turn that creeps
  less sweeps other space: one centre let a simulated turn 0.23 m into a leg), and the creep
  after the turn (`turn_settle_time`); `turn_room(...)` applies the profile (drift, front gap,
  creep); `turn_rate(...)` is the turn-rate cut of the guard and the mux: a creeping body needs
  room at `MIN_TURN_RATE` (else 0) and a cut is checked again at its own rate until it holds;
  `turn_fits(...)` plans a turn at `MIN_TURN_RATE` with the room to stop from it;
  `backup_for_turn(...)` is the shortest straight back-up after which a turn fits (obstacles
  with the yaw margin, unseen space, the free distance behind), inf when none. Without creep the
  turn room is exactly what it was. The known-free turn check sweeps the centres too, at the
  rate it caps to (`turn_drift_rate` included, never below `MIN_TURN_RATE` for a creeping body).
- `robot.limits.turn_creep_fast_rate` (rad/s, 0: off) and `turn_creep_fast_scale` (1): a
  rate-aware creep for a body that creeps while it turns in place. The forward creep falls
  linearly from `turn_forward_*` at `MIN_TURN_RATE` to `turn_creep_fast_scale` of it at the fast
  rate and is held above, so a turn turns about its own, smaller circle (`creep_scale`,
  `rate_aware`). In place of the room at `MIN_TURN_RATE` every creeping turn needed, the slow
  rates it passes through are swept: the ramp-up and the braking (`w / max_yaw_accel` each way)
  creep at up to the full creep, the ramp-up from `base_link` or moved first (`turn_creep` rows
  of `sweep.CREEP_COLUMNS`: centre, start, aside, which `rotation_room` reads), the braking ahead
  (`vx w / max_yaw_accel`) and aside (`vy w / 2 max_yaw_accel`), and the settling creep goes on
  at the turn's own forward creep. `turn_rate` and the known-free turn check a turn at its own
  rate and a cut at the rate it is cut to (`own_rate`, `fastest_rate`); `creep_reach` covers
  every rate; planned turns (`turn_fits`, `backup_for_turn`, `turn_reserve`) stay at
  `MIN_TURN_RATE`. A simulated ramped turn creeping up to the model (none to all of it during
  the ramp-up) enters what it allows by 6 mm at most. Off, every number is what it was. On the
  S10 (1.0 rad/s, scale 0.6, `max_yaw_accel` 1.6) a pivot at 1.0 rad/s needs a clear ring of
  0.72 m left / 0.76 m right (creep alone), 0.71 / 0.75 m before; at 0.3 rad/s 0.74 / 0.78 m.
- `known_free.turn_unseen_cap` (`KnownFreeConfig`, false): a turn whose sweep enters unseen
  space is capped, not refused, at the rate whose fastest swept point (`reach_radius` times the
  rate plus the creep at that rate) moves at `unseen_speed` (`safety.unseen_turn_rate`), the
  translation's ISO 3691-4 cap for turns; `turn_drift_rate` at most and never above the turn
  asked for. S10, 0.3 m/s: 0.38 rad/s left, 0.32 right.
- `robot.body.boxes` (`RobotProfile.body`, `robot.Body`): rigid parts beyond the footprint box
  (a LiDAR guard, a bumper, actuators), six values per part, x and y in base_link, z above the
  floor; empty by default. `Body.contains(xyz, base_height, margin)`, `Body.parts()`.
  dharma_perception masks them in the self filter and treats them as occluders;
  `RobotProfile.reach` is the footprint grown to hold every part, the collision box for the
  protective field and the guard. `Footprint.grown(front, rear, side)` and
  `Footprint.enclosing(body)`. The motion checks keep every part clear too: `RobotProfile` hands
  its footprint the parts in xy (`Footprint.parts`, four values per part, not a parameter;
  `Body.xy()`), which `Footprint.boxes()`, `Footprint.reach_radius` and the `safety` sweeps,
  turns and known-free rule read.
- `config.derived(default)`: a configuration field no parameter sets (no entry, no docs); the
  code fills it from other fields.

- `io.SiteTag.name`: the operator's label, an optional `name` in `tags.json` (1-48 characters,
  no line break, no space at the ends); `label` is the name, else the frame. Read and written
  with the declarations; a bad name is a problem of the file.
- `io.write_site_tags(path, tags)`: writes exactly these tags, declarations and poses (the
  others are removed; other keys of an entry that stays are kept; `.bak` as always).
- `io.tag_catalog`: tags declared by name, AprilTag `tag36h11` only: `declare`, `edit`,
  `delete` (a `TagChange`, or `TagRefusedError` with one line for the operator), the rules
  `id_problem`, `size_problem`, `role_problem`, `family_problem`, `tag_frame(id)`
  (`tag36h11:<id>`, the frame apriltag_ros gives a tag without a table) and `facing_yaw(pose)`.
  `declare(..., again=True)` declares a tag anew without a pose also with the same id and size;
  a pose without declaration under `tag36h11:<id>` becomes the declared tag (also after a
  rename; `edit` gives such an entry a name or role, never an id, size or family alone,
  `undeclared(tag)`); a name may not be the frame of another tag.
- `io.write_tag_poses(path, poses, held)`: writes recorded poses in one read and one write, only
  for the tags the file still holds as `held` says (same id, family and size); returns the
  frames left out.
- `io.locked(path)`: an exclusive advisory lock on the directory of `path` (the site manager and
  localization rewrite `tags.json` under it).
- `ros.tf.lookup_in(buffer, target, source, stamp, now)`: the lookup of `TfCache.lookup` on any
  tf2 buffer (it raises `TransformException`), for a node that looks up what it broadcasts, and
  `ros.tf.CACHE_SEC` (10 s), the history a `TfCache` keeps.
- `DharmaNode.release_tf()`: destroys the TF listener (the `/tf` and `/tf_static` readers) and
  its buffer; the next `tf` builds a new one. `tf` and `release_tf()` share a lock, so a lookup
  on another thread finishes on the cache it holds.
- `compat.MultiThreadedExecutor`, the executor of `run(threads=n)` and `compat.make_executor(n)`
  for `n > 1`: rclpy's, except that a subscription destroyed after the wait found it ready gives
  no message, as on Jazzy. Foxy and Humble raised `InvalidHandle` from that take in a worker
  thread, outside the handler's `try`/`finally`: the callback group stayed busy and `spin_once`
  raised the error, which ended the node (a `release_tf()`, or an input dropped while idle, while
  its messages arrive). `compat.InvalidHandle` is rclpy's `InvalidHandle` on every distro
  (`rclpy.handle` on Foxy); the Python 3.8 check reports an import from `rclpy.exceptions`.
- `SENSOR_LATEST` in `dharma_utils.ros` (and `ros.qos`): best effort, keep last 1, volatile, for
  an input that is only worth its newest sample. It matches reliable, best-effort and
  transient-local publishers alike.
- `run(..., events=True)` and `compat.make_executor(threads, events=True)`: rclpy's
  `EventsExecutor` where rclpy has it (Jazzy, rclpy 7.1.4 and later), the single-threaded
  executor on Foxy and Humble and a multi-threaded one for `threads > 1`. The environment
  variable `DHARMA_EVENTS_EXECUTOR` overrides every node of a process (`1` on, `0` off;
  `compat.events_wanted`), the node logs `spinning on the events executor`, and
  `compat.is_events_executor` tells it apart. `compat.stop_executor` stops it too (its C++
  `shutdown` has no signature for `inspect`).
- `DharmaNode.TF_DYNAMIC` (default `True`): a node that sets it `False` gets a `tf` that listens
  to `/tf_static` only. `TfCache` and `GlobalTfListener` take `dynamic=`.
- `safety.separation_speed` and `safety.protective_distance` take `creep_speed` (default 0: no
  change): below it the person allowance shrinks in proportion to the speed; the protective
  distance stays continuous and its inverse exact. `safety.person_share(speed, creep_speed)`
  returns that share.

### Changed

- `robot.Limits` lives in `robot/limits.py` (with `fixed`), `robot/profile.py` had outgrown
  300 lines; `dharma_utils.robot` and `robot.profile` still export both.
- `TfPublisher.send` (`tf_out.send`) returns the `TransformStamped` it broadcast.
- `DharmaNode.create_publisher` gives a publisher no QoS event handlers unless `event_callbacks`
  is given (`compat.no_publisher_event_handlers()`, new): rclpy added two to every publisher on
  Jazzy (incompatible QoS and type), waitables that every executor wake-up walks. rclpy's
  `/parameter_events` publisher and the tf2_ros broadcasters of `tf_out` are created through it
  too.
- `run()` wakes the executor once a second to see a stop signal (`WAKE_UP_SEC` 1.0, was 0.1): an
  idle node spun ten empty rounds a second. A node with nothing due stops up to a second after
  SIGINT or SIGTERM (ros2 launch waits 5 s).
- `ros.pointcloud.read_xyz` reads a little-endian float32 cloud with x, y and z at bytes 0, 4
  and 8 (the S10's LiDAR, most drivers) through a strided view of the message instead of two
  copies of every byte: 1.8 instead of 4.1 ms for the S10's 91,140 points of 26 bytes on an
  x86 PC (Core Ultra 9 285K).
  `read_xyz(msg, drop_zero=True)` drops the 0, 0, 0 points of an organised cloud in the same
  pass. Other layouts take the general path; both give the same points, bit for bit.
- `TfCache.edge_ages` parses the TF buffer with libyaml (`CSafeLoader`) when PyYAML has it: the
  pure-Python loader cost most of a core at 10 Hz on an ARM robot computer.
- A TF listener keeps the newest `TF_DEPTH` (10) messages of `/tf` (was 100): one that falls
  behind skips older transforms instead of working through them. `/tf_static` keeps
  `TF_STATIC_DEPTH` (100), reliable and transient local, as before.
- `ros.pointcloud.xyz_cloud` hands the points to the PointCloud2 as an `array('B')`, not
  `bytes`: the generated `data` setter of Foxy and Humble checks every byte of any other value in
  Python (unless Python runs with `-O`), 1.3 ms of a desktop core for 4000 points, about ten
  times the rest of dharma_perception's `perception/cloud_preview`; dharma_sim's cloud is
  cheaper too. Jazzy checks only with `ROS_PYTHON_CHECK_FIELDS=1`.

- `Body.contains` tests part by part only the points inside the box around every part (98k
  points of the S10's cloud: 0.2 instead of 0.7 ms on a PC); the result is the same.

### Fixed

- The known-free turn check kept `known_free.turn_margin` from the footprint box only
  (`UnseenSpace.beyond`): unseen space 3 cm beside a part (an S10 LiDAR guard) counted, and a
  pivot was capped at about 3 degrees for any margin below 0.12 m. `safety.beyond_body` moves
  each ray's nearest point on until it is the margin beyond the parts too (the follower's room
  check uses it as well); without parts nothing changes.
- `ros.compat.declare_parameter`: an empty float array default (such as `robot.body.boxes`)
  is declared with its type and without dynamic typing, which rclpy refuses together.

- `io.valid_name` took a name that ends in a newline (`'lobby\n'`) for valid: `NAME_RE` ended in
  `$`, which also matches before a final `\n`; it ends in `\Z` now, so a site, route or file
  stem name with a line break is refused.

## [0.4.0] - 2026-12-08

### Added

- `ros.run_or_exit(node_factory, ...)` and `ros.launch.stop_on_config_error(action)`: a node
  that refuses its configuration at start exits with `ros.run.EXIT_CONFIG` (78) and the launch
  shuts down instead of respawning it. They were copies in dharma_navigation and dharma_control.
- `ros.convert.parameter_number(value)` (a double or integer `ParameterValue` as a float, else
  `None`) and `ros.convert.response_success(response)` (`(success, message)` of a Trigger-like
  answer), for the nodes that read other nodes' parameters and services.
- `safety.blind`: the unseen-sector check the follower's guard and the mux's field (AUTO)
  both ran on their own copies: `brakes_into(footprint, limits, cmd, points, turn_margin)`
  (braking on the arc of cmd takes the body into points without data), `unseen_points`,
  `arc_poses`, `BlindConfig` (`blind.turn_margin_m`) and `TURN_MARGIN_M`. Same decisions as
  before on both sides (dharma_navigation's `test_blind_shared.py` compares the follower's former
  code on a grid of commands).
- `robot.odometry.watch` (bool, default `true`): `false` declares that the robot runs with its
  odometry unwatched, an explicit opt-out the bringup and health read (dharma_bringup lets
  `robot.launch.py` start without the odometry rate, frames and topic; dharma_health reports
  `odometry:unwatched` while it then watches no odometry).
- `param(choices=...)` takes a function as well as values: it is asked each time the choices
  are read (the range check, the parameter description, the console), so a parameter that names
  a plugin offers every registered name, those of installed plugins too. `Spec.choices` is a
  property now; the stored tuple or function is `Spec.allowed`. An empty-string choice is written
  `""` in the description (`which one ("" | a | b)`), which dharma_rviz reads as the empty string.
- `config.dotted(values)`: nested parameters as dotted names (`{'a': {'b': 1}}` -> `{'a.b': 1}`),
  one implementation for the packages that read parameter files.
- `io.write_bytes_atomic(path, data)` (`write_text_atomic` writes through it), `io.fsync_dir`
  and `io.encode_map(data, resolution, origin)`: the map_server PGM and YAML of an occupancy
  grid, shared by dharma_sim's site fixture and dharma_mapping's map writer.
- `DharmaNode.now_sec()`: the node clock in seconds.

### Changed

- README: the Dharma section lists every part of the stack, as the other packages' READMEs do.

### Removed

- **BREAKING** `io.TAG_FAMILIES` and `io.TAG_ROLES` are private now. No package read them: the
  tags file is checked inside `io` (`read_site_tags`, `write_tags`), and the detector maps the
  neutral family names itself. The known families are listed in the README; `io.TAG_ROLE_DOCK`
  stays public.
- **BREAKING** Names without a caller outside dharma_utils (worklist T9): `math.Hold`,
  `math.flatten` and `io.read_tags` are gone (`io.read_site_tags` returns every entry, its
  `pose` None when not surveyed). `math.finite`, `io.NAME_RE`, `io.format_route`,
  `config.resolve_annotation` and `ros.TfResult` stay in their modules but leave the subpackage
  exports.

### Fixed

- `DharmaNode.create_subscription` adds no QoS event handlers unless `event_callbacks` is given.
  On Jazzy any event handler makes a `MultiThreadedExecutor` busy-wake once a publisher is
  matched. A node with one plain `/tf` subscription saw its 50 Hz timer drop to 3 to 30 Hz;
  without handlers it stays at 50 Hz. This covers every stack node that spins with `threads > 1`
  (localization, site manager, planner, path follower, docking).

## [0.3.0] - 2026-12-07

Foxy support: ROS 2 Foxy (Ubuntu 20.04, Python 3.8) next to Humble and Jazzy.

### Added

- `ros.compat.parameter_overrides(node)`: the parameters a node was given at start (files,
  command line, constructor) as name and value, declared or not.
- `ros.compat.wrap_publish(publisher, wrap)`: puts a wrapper in front of a publisher's
  `publish`.
- `ros.launch.boolean(value, name)`, `sim_time(value)`, `parameter_files(defaults, files)` and
  `parameters(node, defaults, files, overrides, use_sim_time=)`: one way to read a boolean
  launch argument (`true` / `1` / `yes` / `on`, `false` / `0` / `no` / `off`, any case; another
  word raises `ValueError`) and to assemble a node's parameters (defaults, the set files, then
  the launch arguments; an empty argument overrides nothing; a set file that is missing raises
  `FileNotFoundError`). Launch files no longer need to parse `use_sim_time` themselves.
- `testing.check_manifest(root)`: compares the imports of a package with its `package.xml`.
  It reports every import that is not declared (a ROS package under its own name, a Python
  module by its rosdep key, `test/` may use `test_depend`, imports guarded by
  `except ImportError` are optional unless the handler raises again) and, for the rosdep keys
  it knows, declared keys that nothing imports. A module without rosdep key is named under
  `<export>` as `<undeclared_import module="...">reason</undeclared_import>`; an import of it
  that is not optional is reported, because rosdep cannot install the module.
- `package.xml` names loguru as such a module: rosdep has no key for it on Ubuntu 20.04, 22.04
  or 24.04, it stays optional and is installed by hand (README, Build). A test writes through
  the console and file sinks with loguru blocked, so CI covers the path without it.
- `testing.check_package` reports docstrings of more than one line: the convention is a
  one-line docstring, details belong in the README or a short comment.
- `ros.compat`: `init` / `try_shutdown` (repeatable on Foxy), `ExternalShutdownException`,
  `ParameterUninitializedException`, `parameter_descriptor`, `declare_parameter`,
  `parameter_value`, `make_executor`, `create_timer`, `tf_buffer`.
- `ros.launch`: `node()` (respawn, `ros_arguments`) and `group()` (`forwarding`) where supported.
- `config.resolve_annotation` / `config.type_hints`: PEP 604 / 585 hints on Python 3.8.
- `plugins.entry_points(group)` for Python 3.8 to 3.12.
- `math.default_rng`: `numpy.random.default_rng`, or `LegacyGenerator` on numpy < 1.17;
  `LegacyGenerator.integers(dtype=)`.
- `math.default_rngs(seed, n)`: independent child generators (`SeedSequence` on numpy 1.17+).
- `ros.launch.node_overrides(node, values)`: launch arguments win over the package defaults
  file on Foxy too (written under the node's name as well as `/**`).
- `ros.compat.resolve_topic_name(node, name)` (Foxy has no `Node.resolve_topic_name`).
- `testing.check_package` reports what breaks on Python 3.8 / Foxy at runtime (3.9+ builtins and
  keywords, runtime `list[int]`, distro-specific rclpy / launch arguments); `# foxy: ok` skips a
  line.
- CI: Foxy in the build and test matrix.
- `ros.compat.stop_executor(executor, timeout_sec)`: stop callbacks and wait (bounded) for the
  running ones, worker threads included, on every distro.
- `DharmaNode.destroyed`; `DharmaNode.create_publisher` returns publishers whose `publish()`
  is dropped once the node is destroyed.
- `run(..., exit_deadline_sec=8.0)`: the first stop signal arms a deadline; a node still alive
  then (stuck in a callback, a shutdown hook or a thread the interpreter waits for at exit)
  prints the stack of every thread and exits with 1 instead of hanging until SIGKILL.
- `safety.swept_clearance` (with `box_distance`, `entry_distances`, `rounded_entry_distances`,
  `ALLOWANCE_M`) and `safety.protective_distance` / `separation_speed`: the swept footprint and
  the ISO/TS 15066 speed and separation model, until now copied byte for byte in
  dharma_navigation and dharma_control. Those packages switch to these in their own pull
  requests; the code is unchanged.
- `RobotProfile` describes the sensors, the odometry source and the driver:
  `robot.sensors.lidars` / `imus`, `robot.odometry.*` and `robot.driver.*` (README, Robot
  description), all read-only after start, with defaults that change nothing. `Driver.resolve`
  gives a driver topic's absolute name. `robot.sensors` has `Lidar`, `Imu`, `Sensors`,
  `read(values)` and `known_names(values)` for the per-sensor sections
  `robot.sensors.lidar.<name>.*` and `robot.sensors.imu.<name>.*`.
- `DharmaNode.declare_sensors()`: declares the section of every listed sensor and returns
  `Sensors`; a section of an unlisted name, an unknown field or a missing `topic` / `frame`
  raises `ConfigError` naming the parameter. `declare_robot()` now declares once and returns
  the same `LiveConfig` on later calls. The unknown-parameter warning skips
  `robot.sensors.lidar.*` and `robot.sensors.imu.*`, which nodes without `declare_sensors()`
  receive too.
- `io.SITES_DIR` (`~/dharma/map`): the one default of the sites directory.
- `io.SiteTag`, `io.read_site_tags(path)`, `io.TAG_FAMILIES`, `io.TAG_ROLES`: the tags file of a
  site declares each tag's `id`, neutral `family`, `size` (m) and `role` (`dock`); the pose keys
  are optional until the tag is surveyed. Unknown families and roles, wrong types and partial
  poses are reported as problems.
- `ros.compat.no_event_handlers()`: `event_callbacks` for `create_subscription` that add no QoS
  event handler, on Foxy, Humble and Jazzy.
- `robot.MEASURED` and `robot.require_measured(profile)`: the body (`base_height`,
  `footprint.*`) and the limits (`limits.*`) have defaults that are placeholders, not
  measurements. `RobotProfile.given` holds the fields the `robot.*` parameters set (`None` when
  the origin is unknown, as for a profile built in a test), `placeholders()` the fields left at
  their default, and `require_measured` returns the `robot.*` names of the measured fields that
  were not set. `DharmaNode.declare_robot(measured=True)` raises `ConfigError` naming each of
  them, so a node that moves the robot refuses to start with an empty `robot.yaml`. Without
  `measured` nothing changes: nodes that only display, plan or map still run on the defaults.
- `ParamBinder.declare(cls, prefix, mark)`: `mark(value)` may annotate the built value.
- `ros.launch.defaults_file(path, namespace)`, `full_name(node, namespace)`,
  `node_namespace(context, namespace)` and `parameters(..., namespace=)`: a package's defaults
  may key its node sections `/**/<node>`, so the stack runs under a namespace. Foxy matches only
  `/**` or a node's full name, so there `defaults_file` writes a copy of the file in which each
  `/**/<node>` section is named `/<namespace>/<node>` (order and values kept, `/**` and full
  names untouched, a name that ends up twice raises `ValueError`); from Galactic on it returns
  the file unchanged. With `namespace=` set, `parameters` writes the launch arguments under
  the node's full name, so they still win on Foxy; how its files reach the node on Foxy is in
  Fixed.

### Changed

- `DharmaNode` reads no private attribute of rclpy any more. The check for unknown parameters
  asks `has_parameter()`; what rclpy offers no public way for (the parameters given at start,
  the replaced `publish`, the thread pool of a multi-threaded executor) is taken in
  `ros/compat.py` only. `test/ros/test_rclpy_internals.py` fails when an rclpy release moves
  one of them, and when another module reads a private name. No behaviour change.
- One-line docstrings everywhere; the rationale that mattered kept as short comments.
- Every module starts with `from __future__ import annotations`; ruff targets py38 (rule `FA`,
  required import).
- `io.write_tags` checks the pose length itself (no `zip(strict=)`).
- `io.write_tags` keeps every key of the file that is not a pose key, also for entries it was
  not given, and also takes `SiteTag`s. Before, it rewrote the file with the poses only and
  dropped every declaration.
- `io.read_tags` skips an entry without any pose key silently (declared, not surveyed); it was
  reported as broken.

### Removed

- Helpers that nothing in the stack, the hub or the products called: `math.adjoint`,
  `math.kth_smallest`, `math.mahalanobis2`, `math.mean_angle`, `math.point_segment_distance`,
  `math.quat_multiply`, `GridSpec.size_m`, `ros.time.stamp_age`, `ros.convert.pose_to_matrix`,
  and `LegacyGenerator.permutation` / `.shuffle` (numpy's own are still reached through the
  generator, like every other distribution).

### Fixed

- `testing.Collector` subscribes with `event_callbacks=compat.no_event_handlers()`. With
  rclpy's default QoS event handlers, a node test that spins a `MultiThreadedExecutor` woke the
  executor thousands of times a second on Jazzy once a publisher matched (see TF in the README),
  so the collector itself could starve the node under test.
- `safety.sector_points` counted a `+inf` range as blocked, against `SectorScan.msg`
  (`ranges >= range_max` is free, only `<= BLOCKED` or NaN is blocked): a producer that writes
  `+inf` for nothing in range (REP-117) stopped the robot. `+inf` is now free; `-inf` and NaN
  stay blocked.
- `TfCache.fresh` accepted a transform of any negative age: with `use_sim_time` before `/clock`
  arrived (now is 0), or with a sensor clock ahead of the node, a stale or future transform
  passed as fresh. A transform stamped more than `FUTURE_TOLERANCE` (0.5 s) in the future is
  now refused and `TfCache.error` says so.
- A parameter set that spans two configuration sections (`set_parameters_atomically`) and is
  refused by the later section (read-only field or `ConfigError`) left the earlier
  `LiveConfig` with the new value, so the node acted on values the parameter server did not
  have. `ParamBinder` now builds every affected section first and changes them only when all
  of them accept.
- `ros.launch.WILDCARD_SECTIONS` read an unset or empty `ROS_DISTRO` (a systemd unit or cron
  job that does not source `setup.bash`) as Galactic or later, so on Foxy the `/**/<node>`
  sections were silently dropped. Without `ROS_DISTRO` it now follows the installed launch:
  `launch_ros` without `respawn` is Foxy. The README names this as the one place that reads
  `ROS_DISTRO`.
- `ros.launch.parameters` without `namespace=` passed the defaults file on untouched, so on
  Foxy no `/**/<node>` section reached its node and the node ran on its code defaults without
  an error. The defaults now reach the node on Foxy with or without `namespace=` (see the
  next entry).
- `ros.launch.parameters` rewrote only the defaults file for Foxy, and named its sections for
  one namespace: a robot, site or product file in `files` with a `/**/<node>` section (as
  `dharma_console menuconfig` writes them) reached no node on Foxy, and a node pushed into a
  namespace (`PushRosNamespace`) without `namespace=` lost its defaults; the node ran on its
  code defaults without an error. On Foxy each file with a `/**` or `/**/` section (when one
  of the files has a `/**/` section) is now handed to the node as its own copy, in its place in
  the list, keyed `/**`: the node's `/**` and `/**/<node>` values from this file and the
  earlier ones, resolved the way rcl does from Galactic on (one section per name across the
  files, applied in the order the names first appear), so the last copy holds the values
  Humble and Jazzy give the node. A parameter file given to one `Node` reaches only that node,
  so `/**` in the copy means this node in any namespace, however it gets it; no namespace is
  needed. The entries stay plain paths. A file that names the node both as `/**/<node>` and by
  its full name still raises `ValueError`. One Foxy limit is left: an exact full-name section
  in any file still beats every `/**` section.
- `robot.*` could be changed with `ros2 param set` in every node but the control mux, so two
  nodes could hold different footprints or brake models. Every field of `RobotProfile` is now
  read-only after start (`robot.profile.fixed`): change the robot's parameter file and restart.
- ruff skipped `dharma_utils/log` (exclude pattern `log` matched the package): anchored.
- `safety.sector_points` no longer warns about NaN ranges on old numpy.
- `TfCache` (`DharmaNode.tf`) subscribes to `/tf` and `/tf_static` on every distro: Foxy's
  `TransformListener` used the relative `tf`, so a namespaced node never saw any transform.
- `check_package` reports `np.random.SeedSequence` and `.resolve_topic_name`.
- `GlobalTfListener` (`DharmaNode.tf`) made a Jazzy `MultiThreadedExecutor` wake 7,000 to
  17,000 times a second once `/tf` had a publisher: rclpy's default QoS event handlers on its
  reentrant subscriptions kept the wait set ready, the executor thread held the GIL and other
  callbacks ran late. Its subscriptions now have no event handlers and one mutually exclusive
  callback group of their own (about 200 wakeups a second with a 50 Hz `/tf`).
- Crashes at shutdown: `run()` raised KeyboardInterrupt from the signal handler wherever the
  main thread was, also inside rclpy's message conversion (`take_message` RuntimeError "Unable
  to convert call argument '0'"); worker threads of a multi-threaded executor kept running
  callbacks and published after `destroy_node()` (`InvalidHandle`); a second SIGINT during
  interpreter exit gave exit code -2. Now the signal only stops the spin loop, the executor is
  stopped (bounded wait) before the shutdown hooks and `destroy_node()`, guarded timers do
  nothing and publications are dropped after destruction, and late signals are ignored.

## [0.2.0] - 2026-10-23

### Added

- First release: math (angles, quaternions, SE(3), `Pose2D`, filters, statistics), typed
  configuration, `RobotProfile`, safety model (stopping, swept clearance, sector scans), io
  (atomic files, path guards, routes, sites, fiducials), grid (distance fields, scan matching),
  plugin registry, structured logging (loguru), ROS helpers (`DharmaNode`, `run`, QoS, TF,
  conversions, point clouds, markers, diagnostics) and test helpers.
