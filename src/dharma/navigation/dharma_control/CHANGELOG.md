# Changelog

All notable changes to dharma_control. Format: [Keep a Changelog](https://keepachangelog.com),
versions follow [SemVer](https://semver.org).

## [Unreleased]

### Added

- Position hold while turning in place (`field.pivot_hold.*`, off by default: nothing changes,
  no TF is read). A legged body creeps while it turns in place (the Lynx S10: 0.05-0.10 m/s
  forward, right turns drifting left), so a pivot walks a circle. With
  `field.pivot_hold.enabled`, a turn in place in REMOTE and AUTO (`|vx|`, `|vy|` up to 0.02 m/s,
  `|wz|` above 0.05 rad/s, after `pivot_min_rate`) translates back to where it began: the anchor
  is the base position in the odom frame (TF `robot.frames.odom` <- `robot.frames.base`) of the
  first pose stamped at or after the turn's first command; each command then carries
  `gain` (1.0 1/s) times the displacement back, rotated into the base frame at the heading the
  body has now, less `feedforward` (0.5) times the robot model's creep at its rate
  (`robot.limits.turn_forward_*`, `turn_lateral_*`), capped at `max_speed` (0.15 m/s), the yaw
  rate as sent. No correction while the pose is missing or older than `max_age_sec` (0.3 s);
  beyond `max_offset` (0.3 m) the hold gives up until the turn ends (warned). Any other command,
  a mode change and every zero of the mux (watchdog, e-stop, mode switch) end the turn. The
  health scale, the protective field and the known-free rule check the held command like any
  other; where the field cuts it, the plain turn goes out unless the held one still translates
  and turns no slower, so the hold never slows or stops a turn the field allows. All changeable
  while running; the TF listener runs only while the hold is on. Unit tests (the law on a
  simulated S10 that creeps as measured, with late poses and a late robot: within 4 cm over 90
  and 360 deg at 0.6 and 1.0 rad/s, 10-32 cm without; stale poses, the reset rules, the field
  fallback, off unchanged) and node tests (parameters, TF in, REMOTE and AUTO). README, Position
  hold while turning in place.
- `field.pivot_min_rate` (rad/s, 0: off): in REMOTE a turn in place (`|vx|` and `|vy|` up to
  0.02 m/s, `|wz|` above 0.05 rad/s) slower than it goes at it, at most `max_wz`, the sign kept.
  A legged robot that walks on while it turns walks a circle at a slow turn (the Lynx S10: about
  0.4 m radius at 0.3 rad/s, under 0.1 m at 1.0 rad/s), which the field refused in any real
  space, and an operator's app sends slow turns only. The rate is raised after the envelope and
  before the health scale, the protective field and the known-free rule, which check the faster
  turn and may still slow or stop it. Never raised: AUTO, a command that translates, a turn up to
  0.05 rad/s, a zero (re-arming, the e-stop) and the release ramp's output.
- Static and moving obstacles (`field.static_enabled`, off by default: no change). With
  `perception/safety_moving` (the safety scan without the obstacles perception knows to be
  static, sent with every scan) a static obstacle gets no person allowance (`field.human_speed`)
  and its own sizes, `field.static_margin` ahead and `field.static_lateral_margin` beside the
  swept path (default -1: the moving sizes; at most them; changeable while running), floored by
  `field.static_min_gap` (default -1: `field.min_gap`), in the translation and along the arc of a
  curved command. Moving obstacles keep every rule; a turn in place keeps its room for both.
  While a static obstacle is within `field.static_slow_distance` (0.5 m) of the body or a part,
  the translation is capped at `field.static_slow_speed` (0.3 m/s): a person standing still may
  move. A `safety_moving` that is missing, of another scan (stamp, frame, sectors, blocked
  sectors), nearer than its scan or received past `field.scan_timeout_sec`: every obstacle is
  moving, as before; `control_mux: static obstacles` on `diagnostics` (WARN while unused).
  `control/field_view` adds `static`, booleans parallel to `points`, only with the feature on and
  a fresh `safety_moving`; static points get their level from the static sizes. Lynx S10 Pro
  limits, 0.06 m static sizes (its 0.05 m self-filter bands plus 1 cm): the robot may go on until
  0.07 m before a static wall ahead of its guard in AUTO (0.35 m for a moving one), 0.06 m in
  REMOTE (0.115 m), and a 0.3 m/s, 0.15 rad/s curve along static walls fits a 0.72 m aisle (0.80
  m). README, Static and moving obstacles.
- The field's turn check sweeps the sampled turn centres of a body that creeps while it turns
  in place (`robot.limits.turn_forward_*`, `turn_lateral_*`, `turn_settle_time`; 0 by default:
  unchanged) with `dharma_utils.safety.turn_rate`, as the follower's guard does: a turn the
  guard lets go passes the field at that rate.
- `known_free.turn_unseen_cap` (false): a turn whose sweep enters unseen space goes at the rate
  whose fastest swept point moves at `known_free.unseen_speed` (`known_free.turn_drift_rate` at
  most), not refused. With `robot.limits.turn_creep_fast_rate` the field's and the known-free
  rule's turn checks take each rate's own creep (dharma_utils). The known-free turn margin is
  kept from the body parts too (a fix in dharma_utils).
- The protective field's sizes (`field.margin`, `field.remote_margin`, `field.lateral_margin`,
  `field.yaw_margin`) change while running, logged at WARN; the field view carries them as
  `settings`. The app's `field_size` keeps them in the robot's tuning file.
- `field.steer_straight` (off by default): a steering command, one that moves more than it
  turns, is checked along its arc only and no longer held by the room to turn in place; when its
  turn does not fit beside the walls but the lane straight on is clear, it drives straight on.
- `control/field_view` (`std_msgs/String`, JSON), 2 Hz while someone subscribes (dharma_bridge
  for the app): the stop and limited zones of the newest command (the footprint swept along
  its heading to the distance where an obstacle stops it and where one slows its speed; all
  around a standing robot), the safety scan's points with the zone they are in (0 none, 1
  limited, 2 stop; the turning ring while turning), the blind sectors and the field state of
  `control/status`. Its failures are logged and never engage the e-stop. README, Field view.
- Three protective field options for narrow aisles, read-only, off by default (no change for a
  robot that does not set them):

  - `field.arc_extension` (`arc`): `straight` checks the gap beyond a curved command's stop (the
    margin, the person's distance) straight on along the heading reached at the stop instead of
    along its arc, which swung it into the side walls of a narrow aisle and limited curved
    commands whose stopping arc was clear. The stopping arc is unchanged; a scaled command is
    checked again (bisection when it does not fit).
  - `field.remote_creep_speed` (0 m/s, off): in REMOTE below this speed the person allowance
    shrinks in proportion to the speed, so an operator can creep up to an obstacle (Lynx S10 Pro
    limits, 5 cm margins, 0.1 m/s: stops 0.115 m from a wall where AUTO keeps 0.33 m). A person
    walking into the robot may meet it while it still moves at up to that speed, faster when
    the scan comes later than `reaction_time` covers. AUTO unchanged.
  - `field.release_ramp` (false): after the field cut a command or the mux published a zero
    itself (watchdog, e-stop, mode switch, a dropped command) the output grows back from the
    robot's estimated speed (the outputs followed at `max_accel` up, `max_decel` down) by at
    most one step of `max_accel` and `max_yaw_accel` (at most 0.1 s) above it, never below the
    last output, keeping its direction and curvature; reductions pass at once. A brief cut gives
    the speed back almost at once, after a stop the robot starts from standstill (also after the
    neutral commands that re-arm a source), and the field checks the grown command again.

  Tested offline (unit tests with the Lynx S10 Pro footprint and limits, the node with the
  options set). Not tried on a robot yet: try them in an empty aisle first, slowly, someone at
  the e-stop (boxes 0.65 m apart, a wall ahead, a turn at 1.0 m).

### Changed

- REMOTE is never frozen by a blind or stale scan or by health (owner): unseen sectors cap it at
  `field.remote_degraded_speed`, obstacles it sees still limit it with `field.in_remote`, and
  health's speed scale applies to AUTO only. `field.remote_unseen_hold: true` brings back the
  hold toward unseen sectors (S9), `health_in_remote: true` the health scale in REMOTE.
- `field.remote_degraded_speed` goes up to 10 m/s: above the robot's fastest point it caps nothing
  (REMOTE at full speed through a blind scan).
- control_mux_node reads `perception/safety_scan` with `SENSOR_LATEST` (a queue of one, was
  five): after a busy moment the field is checked against the newest scan, not an older one.

### Fixed

- `field.steer_straight`: a steering command whose translation the field stopped went on as an
  unchecked turn in place (a 0.3 m/s, 0.15 rad/s command in a 0.54 m aisle of the Lynx S10 Pro
  turned at 0.15 rad/s where a turn in place is refused). Its turn is now checked as a turn in
  place; a steering command that still moves is checked along its arc only, as before.

## [0.4.0] - 2026-12-08

### Changed

- The swept footprint and the ISO/TS 15066 separation terms come from `dharma_utils.safety`:
  the copies `core/sweep.py` and `core/separation.py`, kept byte-identical with
  dharma_navigation, are removed, so the field and the follower guard share one
  implementation. No behaviour change.
- AUTO with partial coverage (owner decisions "AUTO with partial coverage" and "AUTO turning
  with a blind rear", option A): a scan with some sectors without data no longer stops AUTO
  outright. The field limits the command by the seen sectors as usual and stops it as a whole
  only when its braking arc would take the body into a sector without data: the side that
  leads the translation never enters one, and a turn may swing the body into one by at most
  `blind.turn_margin_m` (new, 0.10 m, read-only). With the rear LiDAR silent AUTO drives
  forward and turns but does not back up, at any speed: a command whose braking distance is
  shorter than the gap to the unseen points plus one step has its translation also checked
  straight over that distance, so a slow reverse does not creep into a silent rear. A stale
  or fully blind scan still stops AUTO, the field still reports BLIND, and REMOTE is unchanged.
  A scan counts as fully blind when every one of its sectors is without data, also when it is
  short of a full circle by less than one sector (which the mux accepts as a full circle). The
  points without data start where the follower's start, 3 cm beyond the body grown by that gap
  (before: 2 cm beyond the body edge), so the follower and the mux refuse the same motions; a
  test in dharma_navigation checks that the follower refuses every one the mux refuses. The rule
  is unchanged by the owner decision "AUTO corners with blind sectors" (option b): the holonomic
  follower turns only in place at corners while sectors are blind, and with the mux in the loop
  a holonomic and a pure_pursuit robot with a blind rear quarter both finish an L route without
  a command changed by the mux.

### Removed

- **BREAKING** The copies now shared in dharma_utils: `utils/startup.py` (use
  `dharma_utils.ros.run_or_exit` and `dharma_utils.ros.launch.stop_on_config_error`),
  `core.config.BlindConfig` and `TURN_MARGIN_M`, and `core.blind.body_edge`, `unseen_points`,
  `GAP_M`, `STEP_M`, `LEAD_M` (use `dharma_utils.safety`). Same behaviour; an import of the old
  names fails.

## [0.3.0] - 2026-12-07

Foxy support: ROS 2 Foxy (Ubuntu 20.04, Python 3.8) next to Humble and Jazzy.

### Added

- `field.in_remote` (REMOTE obstacle avoidance, default true) can be changed while the mux
  runs, for robots without rear coverage that must still be driven in REMOTE. False makes
  REMOTE ignore the safety scan (obstacles, blind and stale sectors; a stale or blind scan is
  still capped at `field.remote_degraded_speed`); the e-stop, the speed envelope, the health
  limit, the operator watchdog and AUTO are unchanged. Each change is logged as a warning, and
  while it is off `diagnostics` carries `control_mux: remote obstacle avoidance` at WARN once a
  second (OK while on). Before, the parameter was read only at start.
- `cmd_vel` as `geometry_msgs/TwistStamped` with `robot.driver.cmd_vel_type: twist_stamped`
  (default `twist`, unchanged): stamped with the node clock and in `robot.frames.base`, for
  drivers that take only stamped commands. Every command, zero, e-stop zero and shutdown zero
  goes out in the configured type; the mux stays the only publisher, no relay node is needed.
- Docking is its own AUTO source: `control/dock_cmd_vel` next to `control/nav_cmd_vel`. The
  AUTO source that drives keeps AUTO while it commands; commands of the other one are ignored
  with a throttled warning, and it takes over once the first has been silent for
  `nav_timeout_sec`. Docking is disarmed by a release and re-arms like navigation. Before,
  `docking_node` published on the follower's `control/nav_cmd_vel`, and the mux could not tell
  the two apart.
- `control/status` names the docking source: `docking_source` is `docking` while docking is
  the AUTO source that commands, and empty when navigation drives, when docking has been
  silent for `nav_timeout_sec`, and in REMOTE. Before, the status could not tell whether the
  follower or docking was driving. Needs the `ControlStatus.docking_source` field of
  dharma_interfaces.
- The mux counts the publishers on the topic of its own `cmd_vel` publisher once a second, so
  a remapped `cmd_vel` is counted on Foxy too. More than one is logged as an error and reported
  on `diagnostics` (`control_mux: cmd_vel publishers`, ERROR, with the count); none (the mux
  cannot see its own publisher) is an error too. `control/status` has no field for it; the
  message is unchanged.
- `console.py` (entry point `dharma.console`): the nodes and their configurations for the
  Dharma console's menuconfig (dharma_console).
- ISO/TS 15066 separation term in the protective field: `field.human_speed` (0.5 m/s), the
  distance a person walking toward the robot covers until it stands (translation and arc).

### Changed

- **Breaking:** `control_mux_node` refuses to start on a robot nobody measured (S1). It
  declares the robot profile with `declare_robot(measured=True)` (dharma_utils): when the robot
  parameters leave out `robot.base_height`, `robot.footprint.*` or `robot.limits.*` (the
  braking model included), the node stops with a `ConfigError` that names every missing field.
  Before, the field and the brake model ran on placeholder defaults without a warning. A value
  equal to the default counts as set.
- A configuration error at start ends `control.launch.py`: the mux exits with code 78
  (`EX_CONFIG`) and prints the error, and the launch shuts down instead of respawning the mux
  every second for ever with the same traceback.
- **Breaking:** in REMOTE a sector without fresh data counts as blocked, so the robot creeps
  only toward the sectors it sees (owner decision on S9). Before, a fully blind scan (every
  sector blocked, for example every LiDAR silent) or a stale scan let the operator creep in any
  direction at `field.remote_degraded_speed`; now the robot does not move at all. With one of
  two LiDARs silent, the robot still creeps toward the side the other one sees. Turning in place
  counts those sectors as blocked too: the yaw rate is limited as if an obstacle filled the ring
  the turning body sweeps in each sector without data, so the robot turns only while no corner
  swings into one (turning away from a silent side is allowed). With `field.in_remote: false`
  REMOTE stays capped only.
- The launch file builds the parameters with `dharma_utils.ros.launch.parameters` (`boolean`,
  `sim_time`, `parameter_files`) instead of parsing `use_sim_time` and assembling the list
  itself. Two behaviour changes come with it: `use_sim_time:=` with a word that is not a
  boolean (for example `maybe`) stops the launch with an error instead of meaning false, and a
  `robot_params:=` or `params_file:=` that does not exist stops the launch instead of being
  passed on to the node. `use_sim_time:=on` now means true, as in every other package (it
  meant false here).
- **Breaking:** `remote_sources` refuses the names `navigation` and `docking` (the AUTO
  sources); the mux does not start with them.
- Tidy-up: one-line docstrings (the details are in the README). No change in behaviour.
- Every module starts with `from __future__ import annotations`; ruff targets Python 3.8.
- Launch uses `dharma_utils.ros.launch.node` and `node_overrides`.
- **Breaking:** `control/hw_estop` is now a periodic signal, no longer an event input. Once a
  message arrived, silence for `hw_estop_timeout_sec` (now 0.5 s by default and always above 0;
  0 refuses to start) latches the e-stop (`hardware e-stop signal lost`). A bridge that
  publishes only on change (true when pressed, false when released) latches the e-stop 0.5 s
  after any button event. The new `use_hw_estop` (false) makes the signal required from start.
  Before, the default 0 meant a dead e-stop publisher was never noticed. Migration: publish
  `control/hw_estop` at a fixed rate, at least 4 times per `hw_estop_timeout_sec` (10 Hz for
  0.5 s); a robot that set `hw_estop_timeout_sec > 0` to require the signal from start now
  also sets `use_hw_estop: true`.

### Fixed

- The control mux runs under a namespace: `config/control_params.yaml` keys its section
  `/**/control_mux_node`, and `control.launch.py` passes the namespace `PushRosNamespace` set to
  `dharma_utils.ros.launch.parameters`, so a mux launched as `/<namespace>/control_mux_node`
  reads the defaults on Foxy, Humble and Jazzy (on Foxy through a copy of each file for the
  node). Before, a mux in a namespace got none of them. The defaults start with an empty `/**`
  section, so a `/**/control_mux_node` entry of any file wins over a `/**` entry (the robot
  profile's `robot.*`) whatever the file order. Launched at the root, the values are the same as
  before, except that a `/**` entry no longer changes a value the defaults set under the node
  (before, on Humble and Jazzy, it did). Tools that read the defaults by section name must use
  the `/**/control_mux_node` key. An override belongs under the node's full name
  (`/robot1/control_mux_node`; the bare name at the root). On Foxy, a file that names the mux
  both as `/**/control_mux_node` and by its full name in the namespace stops the launch.
- `package.xml` declares what the package imports: `ament_index_python` (launch) and
  `python3-yaml` (launch test). A test (`check_manifest` of dharma_utils) compares the imports
  with `package.xml`.
- With `use_health_limit`, a missing or stale `health/status` no longer means full speed: the
  mux scales by the new `health_stale_scale` (default 0: stop), never above the last requested
  scale, logs a warning and reports the limit in `control/status` `speed_scale`, also while
  the robot stands still. Before, a dead health monitor (or one that reported an error and
  went silent) let the robot drive at full speed after `health_timeout_sec`.
- Translation check with the swept footprint (`core/sweep.py`): the footprint at its own
  orientation slides along the command, widened across it by `field.lateral_margin`; a
  diagonal motion was checked with the bounding box rotated to it and refused passes the body
  makes. Along a body axis nothing changes.
- Shutdown: the three zero commands are 10 ms apart, so each one leaves the process (Foxy's DDS
  publishes asynchronously and the depth-1 command QoS kept only the last of a burst).
- Foxy: `use_sim_time:=` wins over the mux section of the defaults or robot files.
- Node test fixtures use `compat.init` / `compat.try_shutdown`.
- A person walking at 0.2 m/s brushed the robot with the static model (E4 `beside_route`
  seed 15).

### Removed

- `GateResult.health_scale`: nothing read it, and `speed_scale` already includes the health
  scale because it is computed after the health scaling. No change in behaviour.

## [0.2.0] - 2026-10-23

### Added

- `control/hw_estop` input (hardware e-stop, two-channel architecture in the README); release
  is refused while it is pressed; optional `hw_estop_timeout_sec` signal watchdog.
- Re-arm after release, at start and after switching to a remote source: nothing is forwarded
  until the source sent `rearm_neutral_count` neutral commands.
- Protective field limits rotation (`rotation_room`) and combined motion (footprint along the
  stopping arc), not only translation.
- Scan validation: base frame, full circle, receive age (monotonic) and header age; blocked or
  NaN sectors -> BLIND.
- `control/status` (ControlStatus, latched): mode, source, e-stop reasons, armed, field,
  clearance, speed scale.
- `use_health_limit`: `health/status` speed scale.
- Fail-safe: callback errors engage the e-stop (`internal error`); zero three times on shutdown.

### Changed

- Topics and services under `control/`: `control/nav_cmd_vel`,
  `control/remote/<source>/cmd_vel` per source, `control/estop_request`, `control/set_mode`,
  `control/estop/engage` and `control/estop/release` (Trigger).
- Node on `DharmaNode`, logic in `core/` (arbiter, envelope, field, scan, gate).
- Limits, footprint, braking model, kinematics and frames from `robot.*`; one stopping model
  (`dharma_utils.safety`).
- Field on in REMOTE by default (`field.remote_margin`).
- Watchdog and e-stop hold on the steady clock.
- Safety parameters read-only at runtime, validated at start (the node refuses bad values).

### Fixed

- Blind LiDAR (all sectors 0) read as clear.
- E-stop resumed through `set_mode`; release forwarded the next held stick command.
- `SetBool` default request released the e-stop.
- Re-sending the same mode injected a zero; a second e-stop reason overwrote the first.
- `max_decel: 0` crashed, NaN limits disabled the envelope.
- Wrong-frame, partial and NaN scans accepted.

### Removed

- `bridge/*` topics, `bridge/estop` (SetBool), `navigation/pause` calls, `pause_nav_on_remote`,
  own footprint / limit parameters (`field.front`, `max_vx`, ...), `mux.py`,
  `protective_field.py`, ament linter tests.
