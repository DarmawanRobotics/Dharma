# Changelog

All notable changes to dharma_navigation. Format: [Keep a Changelog](https://keepachangelog.com), versions
follow [SemVer](https://semver.org).

Up to 0.3.0 this was the changelog of the repository that held dharma_navigation and
dharma_control, so entries before 0.4.0 cover dharma_control too.

## [Unreleased]

### Added

- The static rule (`safety.static_enabled`, off by default: nothing changes): the follower
  reads `perception/safety_moving` (a `SectorScan` with every safety scan, same header and
  sectors, the nearest obstacle per sector not known static). A sector nearer in the safety scan
  than in the moving scan has a static obstacle there (and the moving one behind it, kept);
  every other obstacle is moving and keeps every rule as before. Static obstacles get
  `safety.static_lateral_margin` (0.06 m) and `safety.static_pass_margin` (0.07 m), at most the
  moving ones, and no person allowance in the guard (the braking model alone,
  `safety.stop_margin` kept; the measured-motion check too), and a static obstacle within
  `safety.static_slow_distance` (0.5 m) of the body caps the translation at
  `safety.static_slow_speed` (0.3 m/s): it may be someone standing still. Turns keep today's
  room to every obstacle. Path shift keeps `path_shift.static_clearance` (0.06 m) to them, in its
  offsets and in lanes, so a corridor between static walls is driven in its middle once that
  clearance fits (the room beside the body compared with `centre_room` is the room to the
  walls). A moving scan that is missing, late (the last pair is used for 0.1 s) or does not
  match makes every obstacle moving, with a warning every 10 s. On the S10 profile (unit-test
  rig, 1 deg sectors) a static corridor of 0.61 m is driven at 0.3 m/s with its middle up to
  4-5 cm off the route (0.60 m only with the route in its middle), 0.66 m without the rule.
- Far sideways past static obstacles (`path_shift.static_max_offset`, 0 by default: off; needs
  the static rule): when no offset up to `max_offset` (or `search_offset` while searching) is
  clear but one would be without the static obstacles, path shift takes the offsets up to
  `static_max_offset` at once, without the patience wait (status `offset ... past static`),
  keeps its side while the obstacle is beside the body, and returns to the route once past it,
  further along. Detours may then run as far from the route; one that ends beyond
  `search_offset` keeps those offsets open. People across the lane still make the robot wait.

- `known_free.turn_unseen_cap` (false), as the mux: a turn into unseen space is capped at
  `known_free.unseen_speed` at its fastest point, not refused. The follower's room check keeps
  the turn margin from the body parts too, and `robot.limits.turn_creep_fast_rate` reaches the
  guard's turn rate (dharma_utils).
- Making room before a turn in place (`make_room.*`, off by default): when the guard refuses a
  turn the follower needs (the approach and joining yaw, turning onto the route after a stop
  point, a corner, a detour heading: a detour run whose turn has no room yet is planned for
  it), it backs up straight with its heading kept by the shortest distance after which the
  modelled turn fits (plus `make_room.margin`), along the driven trail when it ends at the
  robot, at `make_room.speed` (never above `backtrack.speed` nor `known_free.unseen_speed`).
  Only into space known free behind: no obstacle within the braking sweep and
  `safety.stop_margin`, no direction without data, no unseen space (known-free rule), and not
  at all while that rule is on without a fresh `safety_unseen`; otherwise it does not start
  (BLOCKED shows `no room to turn ...`) and waits while it backs. A turn refused because it
  swings into a direction without data is not made room for. It ends on the signed distance
  backed (forward coasting counts nothing), `make_room.timeout_sec` or a pose jump, never
  because the obstacle ahead is no longer seen; `make_room.attempts` until the robot gets 0.5 m
  from where the last one ended (or a backtrack ends), then backtrack takes over. The trail is
  rewound (a straight back-up drops the poses it left ahead), path shift and a detour run go on
  from where the robot is, an approach keeps its position reached until the turn ends. An
  `EMERGENCY` holds every motion as before; `make_room.on_emergency` (off) backs up instead
  when it comes within 0.5 s of a turn in place. Status
  `making room to turn -90 deg: backing up 0.12 / 0.28 m (attempt 1/2)`, then
  `made room: backed up 0.28 m, turning`.
- Backing up a little before a turn in place with something near
  (`make_room.pre_turn_distance`, 0 by default: off; `pre_turn_near` 0.2 m,
  `pre_turn_min_deg` 30): legs swing beyond the modelled body, so a turn of at least
  `pre_turn_min_deg` that the guard lets go, with a seen obstacle within `pre_turn_near` beside
  or ahead of the body, backs up `pre_turn_distance` first when that gives the turn more room
  (the turn model with the body grown by up to `pre_turn_near` keeps more clearance after it, or
  fits only after it); in open space, beside something a straight back-up brings no further
  from, or with only unseen space near it turns at once. Same back-up as making room (space
  known free behind for the whole distance, else it turns at once), not one of the `attempts`:
  once per place (none right after any back-up), never once the turn has started, never while
  an `EMERGENCY` holds the forward motion; at a goal reached it stays within twice
  `approach.position_tolerance`; a back-up for a refused turn goes at least that far. Status
  `making room to turn -90 deg: backing up 0.04 / 0.10 m first (legs: ...)`;
  `pre_turn_distance` 0 stops one going on.
- `make_room.enabled` switched off while a back-up goes on (a live parameter, e.g.
  `ros2 param set`) stops it at once: zero command, the back-up and its attempts forgotten,
  status `making room: switched off (make_room.enabled false), stopped`.
- Retreating from an emergency (`retreat.*`, off by default): an `EMERGENCY` seen for
  `retreat.after_sec` (1 s; the release hold does not count, a gap of 0.3 s or less in the flag
  does not start the wait over, a longer one or a pause does) backs the robot `retreat.distance`
  (0.3 m) away from it at `retreat.speed` (0.15 m/s, never above `backtrack.speed` nor
  `known_free.unseen_speed`), translating only (`wz` exactly 0: a turn of a creeping body walks
  it forward): straight back or up to `retreat.max_angle_deg` (60 deg, at most 75) to the side
  away from the nearest seen obstacle ahead (front-right: rear-left; dead ahead: straight back or
  the freer diagonal), never toward it (sideways or forward only as an escape, below); straight
  back only without `vy`. Only with the known-free rule on and fresh (off or inactive: no
  retreat) and only into space known free for the whole distance (seen obstacles with
  `safety.stop_margin` and the stopping distance, directions without data, unseen space, the
  guard's pass margins); checked every tick (it holds while the room is gone). It keeps to its
  line against creep (the pose, and the measured motion beside it), within `max_angle_deg` of
  straight back; guard cuts scale both axes together. Ends on the signed distance,
  `retreat.timeout_sec`, a pose jump, 0.1 m off its line, 0.02 m forward, its line or its motion
  more than 10 deg beyond `max_angle_deg`, an interruption or being switched off (live: zero at
  once), never because the obstacle vanished; a diagonal one starts the backtrack trail over
  (backtrack then backs straight back). `retreat.attempts` (2) until the route progress gets
  0.5 m past where they started, kept over a new route passing there (a replan); then no more
  retreats there, backtrack still acts. Never with another back-up; `make_room.on_emergency` goes
  first. Status `EMERGENCY: retreating 0.12 / 0.30 m rear-left 60 deg (attempt 1/2)`.
- Escaping an emergency sideways or diagonally forward (`retreat.escape_max_deg`, 0: off by
  default; asked for the S10 in a mall): when no way back within `retreat.max_angle_deg` has room
  (someone right behind), a retreat slides beyond it, up to `escape_max_deg` (0 or at least
  `max_angle_deg`, at most 150; with `vy` only) from straight back to either side: sideways
  before diagonally forward (the least forward first), among equals on the side away from the
  obstacle, then the one with more room. Every check of a retreat holds for it: never a
  direction with any part toward the nearest seen obstacle ahead, space known free for the
  whole distance, the guard's margins, the mux field along its sweep; translating only (`wz`
  exactly 0). It steers within its own angle of straight back and ends 10 deg beyond it (a yaw,
  creep); diagonally forward, 0.02 m forward of its line (not of where it started) ends it. With
  room back nothing changes. Status
  `EMERGENCY: retreat: sliding sideways left 0.12 / 0.30 m (attempt 1/2)`,
  `... retreat: slid diagonally forward right 0.30 m, 105 deg off straight back ...`; with it on,
  `no retreat: nothing known free 0.30 m behind or aside`.
- The guard, detours and rejoining check turns of a body that creeps while turning
  (`robot.limits.turn_forward_*`, `turn_lateral_*`) over its sampled turn centres: the guard
  with `turn_rate` (no slower than 0.3 rad/s, a cut checked at its own rate, as the mux),
  detours and joins at 0.3 rad/s with the room to stop from it (`turn_fits`).
- Turns in place fast enough to stay in place (`turn.pivot_min_rate`, rad/s, 0: off by
  default; `turn.coast`, 0.12 rad): a legged body walks on while it turns in place at about the
  same speed whatever the yaw rate (the Lynx S10 0.05-0.1 m/s: a circle of about 0.4 m radius
  at 0.3 rad/s, 0.2 m at 0.56, 0.08 m at 1.0), in AUTO as in REMOTE. A turn in place the
  follower commands (`|vx|`, `|vy|` up to 0.02 m/s: onto the approach or joining yaw, onto the
  route after a stop point, at a corner, onto a detour heading, the holonomic or NeuPAN
  controller's own turn while the follower holds it) goes at least at `pivot_min_rate`, at most
  `robot.limits.max_wz` (above `approach.max_yaw_rate` and `detour.max_yaw_rate` too), until a
  stopping profile takes over: at most `sqrt(2 max_yaw_accel (|error| - coast))`, so it has
  braked to 0 `coast` before the heading and the robot coasts the rest. Only ever raised: where
  the profile is below the phase's own rate (the last degrees) that rate goes on and stops within
  the phase's tolerance. Not raised: a turn while driving, within 3 deg of its heading or away
  from it, a controller that reports no heading error. Raised before the guard, the known-free
  rule and the mux field, which may slow or stop it as any turn; recomputed every tick, so a cut
  turn goes on at the cut rate and a refused one is refused as before. Controllers report the
  heading error their turn heads for in `PathController.heading_error` (None: unknown; holonomic
  sets it), the tracker passes it on in `TrackOut.heading_error`.
- Hooks for path controllers of other packages (e.g. a NeuPAN wrapper): `avoids` (it passes
  obstacles itself: no path shift, no reactive bending, `navigation/avoidance` not needed; the
  guard, supervisor and the mux's field unchanged), `unavailable()` (not offered and refused as
  `controller` when its library is missing), `planned` (map-frame poses) and `status` (small
  JSON dict), `lane` (the line beside the route it drives: off path and progress count from it,
  at most `path_shift.max_lead` ahead of the robot), `idle(seconds)` (ticks without it: a
  pause, a hold). `ControllerLimits` carries the robot's accelerations and body
  (`ControllerLimits.of(robot, period)`), `TrackRequest.unseen` the points of directions without
  scan data. The follower publishes `navigation/controller` (JSON, latched: controllers offered,
  the active one, its status, `path_shift: {active, offset, target, limit}`: whether path shift
  passes obstacles on the loaded route, its committed and target offset, m +left, and its
  limit) and `navigation/controller_plan` (`nav_msgs/Path`, map frame,
  <= 10 Hz in a run, empty when it ends); `mppi` plans its best rollout. A controller that fails
  to build on a live `controller` change leaves the active one driving (logged).
- Docking at a charging point (`docking_node`). A site may hold a charging point, a map pose
  stored by the app's `mark_dock` (site manager `site/set_charging_point`). `docking/dock` then
  drives there with the normal navigation and its safety (`planner/go_to` on a site with a map,
  else straight legs through the follower, the last one onto the point along its heading),
  turns in place to the point's heading within `charging_point.yaw_tolerance_deg`, runs the
  `hooks.start_charge` services (S10: `/s10/dock`) and then leaves the robot alone, sending no
  command at all, until the driver's `charge_state` reports `charging` (DOCKED; a battery that
  reports charging or full decides only without a `charge_state`). Without a `start_charge`
  hook the robot is docked once aligned. `docking/undock` runs `hooks.stop_charge` and waits,
  without moving the robot, until `charge_state` is `idle` (`charging_point.undock_distance`
  can back away afterwards; default 0); it is not refused for the e-stop, which does not stop
  the robot's own program, and without `stop_charge` hooks and a `charge_state` (the M20) it is
  undocked at once. `docking/cancel` stops going and aligning, never the robot's charging
  program. A program started outside Dharma (or before a restart) is followed, and so is one
  that `charge_state` shows running after a failed answer of the hooks. New states `GOING`,
  `ALIGNING`, `PROGRAM`; new parameters `mode` (`auto`: the dock tag when the site declares one,
  else the charging point; `tag`; `charging_point`), `status_hz`, `charge.state_topic` and
  `charging_point.*`; `DockingStatus` reports `mode` and `charge_state`.

### Changed

- Path shift: with no clear offset, the middle of a lane bounded ahead on both sides is one of
  the lines it compares (the one with the most room ahead wins, as before). 1 deg sector points
  3 m ahead lie up to 5 cm inside a wall, so a tight corridor whose middle is a few cm off the
  route looked too narrow from afar, centring never started and the robot stopped before it
  (S10 rig: 0.62 m static, 0.66 m without the static rule, middle 2-3 cm off the route). Now it
  drives toward the middle, slowly while the walls ahead look near, and centres once in.
- Path shift: while an obstacle ahead limits the forward speed below the route's, the robot
  slides toward its committed offset at the slide speed (up to `path_shift.offset_rate`) and goes
  on along the route at the limited speed, at most the controller's own along its line
  (`PathShift.update(speed=...)`, the tracker's `slide_command(along=...)`). Before, the slide
  waited for a held forward motion, and the holonomic carrot at the limited speed moved the
  robot sideways at a few cm/s toward a person on the route, then detoured.
- Charging-point docking knows `line_charging`, the Driver Contract's word for charging by cable
  (s10_ros2 reports the S10's `Charge` 6 with it, no longer as `charging`): `docking/dock`
  refuses with `the robot charges by cable (charge_state line_charging): unplug it first`, the
  word is no program of the robot's to take over (docking stays IDLE), and it fails a docking
  that is going or aligning. Before, it was not a known word and the battery decided.
- `docking_node` publishes `docking/status` on a change and at `status_hz` (2 Hz, at least
  0.5 Hz) while it does not drive, instead of every 50 ms tick; while it drives, every tick as
  before.
- The tag docking, beside the charging point: `docking/dock` refuses with
  `busy (tag docking <STATE>): dock_cancel first` and `docked (tag docking): dock_stop first`
  (were `busy (<STATE>): cancel first` and `on the dock: undock first`); a robot profile change
  stops a docking only while it moves the robot, so a DOCKED tag docking stays DOCKED (it was
  rebuilt, IDLE); a tick that raises publishes a zero only while docking moves the robot; TF is
  not read while the tag docking is IDLE, so its `docking/status` reports `tag_visible` false
  and `tag_age` inf then (FAILED still reports the tag).
- path_follower_node and planner_node read `perception/safety_scan`, obstacle_avoidance_node
  `perception/sector_scan`, with `SENSOR_LATEST` (a queue of one, was five): a callback that
  falls behind takes the newest scan next.
- obstacle_avoidance_node spins on rclpy's events executor where rclpy has one (Jazzy;
  `DHARMA_EVENTS_EXECUTOR=0` turns it off).
- path_follower_node looks the robot pose up only during a run, and drops its TF listener and
  its `odom` subscription once it has not wanted the pose for 10 s with no run (not with
  `hooks.start`). A route change or a start takes them again; the start waits up to
  `pose_wait_sec` for the pose as before. On the S10, /tf (78 messages/s with the 10 Hz leg
  transforms) and odom (48/s) cost an estimated 13 to 17 % of an A76 core while the follower
  waited for a route.
- planner_node holds the safety scan, the 10 Hz monitor and TF only around goals:
  `perception/safety_scan` is subscribed when a goal begins and dropped 10 s after it ends, the
  monitor timer runs only during a goal, and the TF listener goes 10 s after the last goal or
  plan. `planner/status` reads the pose only during a goal (`remaining` is the plan's length
  otherwise, as before), so no listener is built at the start. A plan waits up to
  `pose_wait_sec` for the pose as before. On the S10, an estimated 11 % of an A76 core while no
  goal is active.
- path_follower_node publishes `navigation/status` every tick only during a run and for 1 s
  after a change of its content or a route, start, stop, pause or resume request; otherwise once
  a second, unchanged (it was every tick, 20 Hz, always). `navigation/markers` and
  obstacle_avoidance_node's `navigation/avoidance_markers` are built only while something
  subscribes. On the S10 the idle status sent 19 needless messages a second to the bridge and
  the planner (an estimated 4 % of an A55 core in the bridge), and both marker streams were
  built for nobody.

### Fixed

- path_follower_node no longer stops for `SCAN_STALE` about every 0.5 s while it follows on a
  loaded core. Its control tick shared one mutually exclusive callback group with every input,
  and rclpy's multi-threaded executor serves a due timer before any subscription of the group:
  ticks that overran their period ran back to back, the safety scan was taken only once it was
  0.5 s old and the tick held with a zero (S10, core shared with the mux: about 100 stops a
  minute at `control_rate` 20 and at 10). The tick now has a group of its own and keeps the
  state lock; the safety scan, `perception/safety_moving`, `perception/safety_unseen`,
  `navigation/avoidance` and `odom` have a third group and a lock of their own (a scan taken in
  after the tick began counts as age 0); the node spins three threads, so a route, status or
  service request that waits for a running tick holds no thread the inputs and TF need. Margins
  and timeouts are unchanged.

## [0.4.0] - 2026-12-08

### Added

- Avoidance modes are plugins: `avoidance_mode` names an `AvoidanceMode` in the registry
  `dharma.avoidance_modes` (`core/avoidance_modes/`), like the controllers and the avoidance
  policies. `path_shift`, `reactive` and `off` are the built-in modes, with the same parameter
  values and the same behaviour; the tracker calls every mode through one interface, so a new
  method (a local planner, for example) is a new plugin. An unknown mode is refused at
  configuration time with the registered ones in the message; a mode that needs sideways motion
  is refused on a diff robot, as `path_shift` is.
- Avoidance modes take parameters, like controllers and policies: a mode declares a `Config`
  dataclass, path_follower_node declares it as `<mode>.*`, the console lists the section, and the
  follower hands the selected mode its values (`self.config`). A change of `<mode>.*` restarts
  the active mode on the same route and progress. A mode name that is a section of the follower
  already (`path_shift`) keeps the follower's own parameters. The built-in modes have none
  (`NoConfig`): their parameters and behaviour are unchanged. Why: a mode such as a local planner
  needs its own settings. The `<name>.*` sections of controllers, modes and policies come from
  one helper, `core/config/plugins.py`, for the nodes and the console.
- `controller` and `avoidance_mode` (path_follower_node) and `policy` (obstacle_avoidance_node)
  offer the registered names, plugins included, as their choices: the parameter description ends
  in `("" | holonomic | lqr | ...)`, so the RViz tuning panel and the console show a list instead
  of free text. `""` stays the default of `controller` and `avoidance_mode` (chosen from
  `robot.kinematics`). An unknown name is refused by the choices check
  (`'x' is not one of [...]`), which replaces the `validate()` check and its message.

### Changed

- The backtrack, detour and potential-field speed clamps use `dharma_utils.math.clamp_abs`: a non-
  finite value (NaN or ±inf) now gives 0 instead of the limit.
- The short `docs/README.md` is removed: it repeated this README, whose header no longer links it.
- The inputs of the follower, the docking node, the avoidance node and the planner have no QoS
  event handlers through `DharmaNode.create_subscription` (its default since dharma_utils made
  it one) instead of per call: `utils/inputs.py` (`quiet_inputs`) is removed, as is the
  planner's explicit `event_callbacks`. No behaviour change. Tests: the event handler test
  checks every subscription of every navigation node, so a new input needs no list entry (the
  planner's copy with three fixed topics is removed); the node tests record with
  `dharma_utils.testing.Collector`, which has no QoS event handlers either, instead of their own
  copy `Inbox`.
- The swept footprint and the ISO/TS 15066 separation terms come from `dharma_utils.safety`:
  the copies `core/sweep.py` and `core/separation.py`, kept byte-identical with dharma_control,
  are removed, so the follower guard and the control mux field share one implementation. No
  behaviour change.
- AUTO with partial coverage (owner decision 2026-12-06, option A): a sector of the safety scan
  without data stops the follower only when the motion would take the body into it, over the
  braking distance and with the arc when turning, instead of stopping every motion. Such sectors
  count as obstacles from the body edge outward for the motion guard, detours, backing up and path
  shift (path shift leaves them out only near a corner, see below). A robot with a front-only scanner drives forward and refuses to back up; a scan
  without data in every sector, or a stale one, still stops it. Directions a scan does not cover
  count as without data. A replan with such sectors goes on unless the path starts into one.
  Before, any blocked sector held the follower (`SCAN_BLIND`) and failed every replan. Only the
  braking arc of the whole command is checked against them, so a forward arc keeps its turn; a
  command whose arc enters one stops as a whole. The control mux applies the same rule in AUTO
  (see dharma_control).
- AUTO turning and corners with sectors without data (owner decisions 2026-12-07, "AUTO turning
  with a blind rear" option A and "AUTO corners with blind sectors" option b): a turn may swing the
  body into a sector without data by at most `blind.turn_margin_m` (new, 0.10 m, read-only, on
  `path_follower_node` and `planner_node`); beyond it the motion is refused, and `0.0` keeps the
  strict rule. The side of the body that leads the translation never enters one, at any speed: a
  command whose braking distance is shorter than the gap to the unseen points plus one step (8 cm)
  has its translation also checked straight over those 8 cm. So with a blind rear a robot refuses
  to back up but turns in place. While the scan has such sectors, an omni robot's final approach
  and its walk onto the route keep the heading until the robot is in position and then turn in
  place, and a holonomic follower on an omni robot stops at every corner of the route and turns in
  place there: within the controller's lookahead of a corner it drives straight on to the line of
  the next leg, turns onto it, and drives on without strafing until it is that lookahead past the
  corner. Meanwhile path shift is held on the route and takes only the seen sectors for obstacles
  (the unseen points beside the body narrowed the lane at the corner and stopped the robot or
  shifted it off the route for nothing); elsewhere it still counts them, so it commits to no
  offset the guard refuses. No detour starts within that reach of a corner (before it, at it and
  past it, and along the whole of a curve tighter than about 4 m radius): an obstacle there is
  waited out until the follower goes `BLOCKED` and replans. The drive to the corner is no faster than
  the translation the follower would command there, so reactive avoidance without a gap
  (`velocity_scale` 0) still stops it. So the front leads every move. With a full
  scan none of this changes. A turn refused for such a sector stalls the follower, which goes
  `BLOCKED` and replans instead of holding without a word. The follower's check of the control mux
  also compares `blind.turn_margin_m` and logs an error when its own is wider than the mux's. The
  guard follows the exact arc of the command (as the mux field does) instead of stepping it, and a
  test checks that it refuses every motion into a sector without data that the mux refuses. With
  the control mux in the loop, as on a robot, and the rear quarter without data, a `holonomic` and
  a `pure_pursuit` robot both finish an L route whose goal faces across the last leg, and the mux
  changes none of their commands; a holonomic robot that starts beside a route facing across it
  walks onto it and finishes it the same way.
- The command shaper sets a smoothed sideways speed below 1 mm/s to exactly 0 when the target has
  none. The filter only tends to 0, and the leftover (for example 7e-6 m/s while turning at 0.45
  rad/s) gave the published command a leading side the guard never checked, which the control mux
  refuses when that side faces a sector without data.

### Removed

- **BREAKING** The copies now shared in dharma_utils: `utils/startup.py` (use
  `dharma_utils.ros.run_or_exit` and `dharma_utils.ros.launch.stop_on_config_error`),
  `core/config/blind.py`, `scan.UNSEEN_STEP`, `scan.UNSEEN_GAP`, `scan.body_extent`, and
  `planning.blind.arc_pose` and `leads_into` (use `dharma_utils.safety`). Same behaviour; an import
  of the old names fails.

### Fixed

- README: the 360° configuration example keys its sections `/**/lidar_sector_node` and
  `/**/obstacle_avoidance_node`, so it reaches the nodes under any namespace.
- `test_estop_fails_docking_and_zero_is_published` waits for the zero command instead of reading
  it once the status says FAILED: the two go out on different topics, so under load the status
  could arrive first.

## [0.3.0] - 2026-12-07

Foxy support: ROS 2 Foxy (Ubuntu 20.04, Python 3.8) next to Humble and Jazzy.

### Added

- `navigation.launch.py` takes a `docking` argument: `docking:=true` starts `docking_node`,
  `docking:=false` (the default, see Changed) starts none, for a robot without a dock. A word
  that is not a boolean stops the launch.
- Backing up when stuck (`backtrack.*`, on): no progress along the route (0.3 m) for 30 s
  while following, the robot backs up 1 m along the way it drove (around corners too, keeping
  its heading there; straight back without a trail) at 0.15 m/s, guarded on the 360° safety
  scan, then follows again with the room path shift and detours lacked; reported `JOINING`
  with the attempt. After 3 attempts at one place it stays `BLOCKED` and waits. Field (L1W):
  wedged where it could neither slide nor turn, it stood until someone moved it.
- `console.py` (entry point `dharma.console`): the nodes and their configurations for the
  Dharma console's menuconfig (dharma_console).
- Detours (`detour.*`): stuck while following (slower than 0.1 m/s for `detour.after_sec`,
  1.5 s, not near a stop point), the robot turns in place toward a gap and drives a straight
  run through it, the body turned onto the heading checked with the guard's model (rotation
  room, swept footprint, margins), within `detour.max_angle_deg` of the route direction, up to
  `detour.length` and no further from the route than path shift goes; the run that gets
  furthest along the route wins. It ends as soon as the way along the route opens again. Field
  (L1W): walls too close to slide with a box ahead, and a robot that cannot strafe behind a
  person, stood BLOCKED with a gap they pass facing it.
- Docking and charging: `docking_node` (`docking/dock`, `docking/undock`, `docking/cancel`,
  `docking/status` `DockingStatus`, `docking/goal`). It finds the dock through the dock tag on
  TF (the site's tag with the role dock, see Changed; any detector: apriltag_ros, ArUco), centres on the tag's approach line, walks
  to `goal.distance` in front of it (forward or backing in), checks the pose, calls the robot's
  `hooks.engage` and `hooks.start_charge` Trigger services and, when asked, waits for the
  battery to report charging; undocking calls `hooks.stop_charge`, `hooks.release` and backs
  away. Omni / legged and diff
  robots; retries after backing off; e-stop / REMOTE end an attempt, a held robot fails it; the
  goal is checked against the control mux field at start. Pure core in `core/docking/`.
- `ControlFieldCheck` takes the log messages of its result (reused by docking).
- Back up after a stop point's inspection: `inspection.reverse_distance_m` (0 = off) and
  `inspection.reverse_speed`; straight along the heading, guarded by the 360° safety scan, ends
  early when the rear is blocked, then rejoins the route or reports BLOCKED with the reason.
- 360° avoidance: every policy evaluates the sectors within `shared.window_deg` of the
  direction of travel (backward while reversing, from `control/nav_cmd_vel`).
- ISO/TS 15066 separation term in the motion guard: `safety.human_speed` (0.5 m/s).
- Pause reason `disarmed`: the follower sends neutral commands until the mux arms it.
- `safety.pass_margin` (0.15 m, the mux's `field.margin`).
- `safety.lateral_margin` (0.10 m, the mux's), `safety.stall_distance`, `safety.stall_yaw_deg`,
  `path_shift.max_lead`, `shared.body_margin`, `control_node` (field margins checked once).
- Path shift patience: held `path_shift.patience_sec` (3 s) with no clear offset, it searches the
  offsets up to `path_shift.search_offset` (1.5 m) and goes around a person or box wider than
  `max_offset` allows (it stood BLOCKED in front of it); back near the route the search ends.

### Changed

- **Breaking:** the dock tag is the tag that the active site declares with the role `dock`
  (site design A9): `docking_node` reads it from `site/tags` (`SiteTags`, latched, from the
  site manager) and the parameter `tag.frame` is gone. `docking/dock` is refused, with a
  message that names the site, until `site/tags` has arrived, when no site is loaded, and when
  the site declares no dock tag or more than one. The frame is captured when `docking/dock` is
  accepted, so a site switch during an attempt does not change it. Migration: give the dock
  tag `"role": "dock"` in each site's `tags.json` and delete `tag.frame` from the overrides.
- **Breaking:** `navigation.launch.py` starts `docking_node` only with `docking:=true`; the
  default is false (site design A8: docking is off unless the product turns it on). The
  composition (dharma_bringup) passes the argument explicitly, so a product that docks turns
  docking on in its configuration; a hand launch without the argument starts no docking.
- **Breaking:** `path_follower_node` and `docking_node` refuse to start on a robot nobody
  measured (S1). They declare the robot profile with `declare_robot(measured=True)`
  (dharma_utils): when the robot parameters leave out `robot.base_height`,
  `robot.footprint.*` or `robot.limits.*` (the braking model included), the node stops with a
  `ConfigError` that names every missing field. Before, those fields fell back to placeholder
  defaults (a 0.80 x 0.56 m body, 0.6 m/s² braking) and the robot drove on them without a
  warning. A value equal to the default counts as set. The planner, the route loader and
  obstacle avoidance do not move the robot and still start on the defaults.
- A node that refuses its configuration at start exits with code 78 (`EX_CONFIG`) and prints
  the error, and `navigation.launch.py` then shuts the launch down. Before, the respawn started
  the node again every second for ever with the same traceback, so a launch with an empty
  robot params file never stopped.
- **Breaking:** docking uses neutral names. State 6 is `ENGAGING` (was `SITTING`, the number
  is the same, as `DockingStatus.ENGAGING`), and the hooks are `hooks.engage` (was
  `hooks.sit`), `hooks.start_charge` (was `hooks.charge`), `hooks.stop_charge` and
  `hooks.release` (was `hooks.stand`), with `hooks.engage_settle_sec` and
  `hooks.release_settle_sec`. An old name stops `docking_node` with an error that names the new
  one, instead of being ignored as an unknown parameter (a legged robot would then dock
  without sitting down or charging). Rename the keys in the product's configuration. The
  `APPROACHING` status message reads `approaching the dock` (was `walking to the dock`), and
  the hook phases live in `core/docking/hooks.py` (`HookPhases`, was `seated.py`).
- Docking: `charge.confirm_timeout_sec` defaults to 0 (charging is not confirmed), because the
  driver contract does not promise `power_supply_status`; a robot whose battery reports
  charging sets it (30 s was the default). A hook group without services now skips its step
  and its settle time: with no hooks a wheeled robot on a contact dock goes `SETTLING`,
  `DOCKED` instead of passing through `ENGAGING` and `CHARGING`, and undocking backs away at
  once.
- `navigation.launch.py` takes a `sites_dir` argument and passes it to `path_loader_node`, so
  the composition hands one sites directory to localization, mapping and navigation. The
  default of `sites_dir` is `dharma_utils.io.SITES_DIR` (still `~/dharma/map`); the package
  defaults file no longer restates it.
- The launch file builds the parameters with `dharma_utils.ros.launch.parameters` (`boolean`,
  `sim_time`, `parameter_files`) instead of parsing `use_sim_time` and assembling the list
  itself. Two behaviour changes come with it: `use_sim_time:=` with a word that is not a
  boolean (for example `maybe`) stops the launch with an error instead of meaning false, and a
  `robot_params:=` or `params_file:=` that does not exist stops the launch instead of being
  passed on to the node. `use_sim_time:=on` now means true, as in every other package (it
  meant false here).
- **Breaking:** `shared.emergency_distance` of `obstacle_avoidance_node` is measured from the
  leading edge of the footprint (`robot.footprint.front`, the rear while reversing), no
  longer from `base_link`; the default is 0.35 m instead of 0.75 m, the same reach for the
  default body (front 0.40 m). Before, a longer body had its emergency distance inside it.
  Migration: subtract the front (or rear) of the footprint from a configured value.
- **Breaking:** `obstacle_avoidance_node` refuses to start, and refuses a parameter set, when
  `shared.safe_distance` (from `base_link`) does not pass the emergency reach: the longer of
  `robot.footprint.front` and `rear` plus `shared.emergency_distance`. Before, it only
  compared `emergency_distance` with `safe_distance`, two distances from different origins, so
  the emergency stop could fire outside the zone where the policies slow down.
- The RViz emergency cone (`navigation/avoidance_markers`) is drawn at the emergency reach
  from `base_link` and points in the direction of travel (backward while reversing). Before,
  it was drawn at `emergency_distance` from `base_link`, inside the default body, and always
  forward.
- The tuning values of path shift, detours and backing up are parameters instead of module
  constants, with the old values as defaults: `path_shift.slide_gain`, `slide_min_speed`,
  `slide_tolerance`; `detour.kp_yaw`, `max_yaw_rate`, `held_sec`, `stuck_speed`,
  `stuck_turn_deg`, `angle_step_deg`; `backtrack.kp_yaw`, `max_yaw_rate`, `look_ahead`,
  `slow_distance`, `rear_hold_sec`. No change in behaviour.
- **Breaking:** `controller` and `avoidance_mode` default to empty, which means "from
  `robot.kinematics`": `holonomic` and `path_shift` on an omni robot (as before),
  `pure_pursuit` and `reactive` on a diff robot. `avoidance_mode: path_shift` on a diff robot
  is refused at start and on `ros2 param set`, because path shift slides sideways. Before, a
  diff robot got the holonomic controller and path shift unless its configuration said
  otherwise, also through `config/navigation_params.yaml`. The README says what is supported:
  omni and diff kinematics only, no Ackermann.
- **Breaking:** `docking_node` publishes on `control/dock_cmd_vel`, its own source of the
  control mux, instead of the follower's `control/nav_cmd_vel`. It needs a dharma_control with
  that source (same release); with an older mux docking does not move.
- Tidy-up: one-line docstrings (the details are in the README), the detour planner split into
  one run per angle. No change in behaviour.
- Path shift passes things beside it parallel: a point beside the body only holds the robot
  when the body touches it (the guard's and the field's rule), so with no offset that has its
  clearance the robot keeps driving its own line while nothing is ahead on it. Field (L1W): a
  person 5 cm beside it, a wall 14 cm on the other side, and the way back to the route past a
  bench beside it held the robot until BLOCKED with nothing ahead. Sliding away from a point
  beside is always reachable (offsets are reached exactly, not in 10 cm steps), the current
  target is kept with its clearance alone, also off the grid, and a guard-held slide goes on
  parallel to the route.
- Path shift lanes: a lane bounded ahead on both sides with less than
  `path_shift.centre_room` (0.25 m) beside the body is driven in its middle, to the
  centimetre: a corridor 0.80 m wide whose middle was 5 cm off the route stopped the robot
  at its mouth.
- An emergency (obstacle in the cone of `obstacle_avoidance_node`) holds a following,
  path-shifting robot only forward: `vx` 0 at once, the slide toward its offset goes on, guarded
  (`path_shift.emergency_slide`, default on; off: zero as before). Field (L1W): a pole in the
  cone held the robot for good with room on both sides.
- `PathShiftConfig` lives in `core/config/shift.py` (still imported by `core/config/follower.py`).
- Every module starts with `from __future__ import annotations`; ruff targets Python 3.8.
- Launch uses `dharma_utils.ros.launch.node` (respawn where the distro has it, `--log-level`
  as ROS arguments on every distro) and `node_overrides` for set arguments.
- MPPI samples from `dharma_utils.math.default_rng` (numpy 1.14 to 2.x; other streams on numpy
  < 1.17, same seeding guarantees).
- `tf2_ros_py` test dependency becomes `tf2_ros` on Foxy.
- CI matrix Foxy, Humble and Jazzy.

### Fixed

- Reactive avoidance (`obstacle_avoidance_node`) takes a safety scan sector at +inf as free
  (`range_max`), as `SectorScan.msg` and the control mux (dharma_utils `sector_points`) say.
  Before, it put such a sector at the robot: with a producer that writes +inf for nothing in
  range, open space in the emergency cone read as an emergency and the robot stopped. NaN, 0 or less and -inf still have no data.
  The dharma_control scan test expected +inf to be blind and failed on every distro since
  dharma_utils #26; it now checks -inf as blind and +inf or `range_max` as free.
- The navigation nodes run under a namespace: `config/navigation_params.yaml` keys its node
  sections `/**/<node>` (`/**/planner_node`, `/**/path_loader_node`, `/**/path_follower_node`,
  `/**/obstacle_avoidance_node`, `/**/docking_node`), and `navigation.launch.py` passes the
  namespace `PushRosNamespace` set to `dharma_utils.ros.launch.parameters`, so a node launched
  as `/<namespace>/<node>` reads the defaults on Foxy, Humble and Jazzy (on Foxy through a copy
  of each file for that node). Before, a node in a namespace got none of them. The defaults
  start with an empty `/**` section, so a `/**/<node>` entry of any file wins over a `/**`
  entry (the robot profile's `robot.*`) whatever the file order. Launched at the root, the nodes
  get the same values as before, except that a `/**` entry no longer changes a value the
  defaults set under the node (before, on Humble and Jazzy, it did). Tools that read the
  defaults by section name must use the `/**/<node>` keys. An override belongs under the node's
  full name (`/robot1/planner_node`; the bare name at the root), which beats `/**/<node>` and
  `/**` in any file. On Foxy, a file that names one node both as `/**/<node>` and by its full
  name in the namespace stops the launch.
- The planner's inputs (`map`, `navigation/status`, `perception/safety_scan`) have no QoS event
  handlers. On Jazzy, rclpy's default handlers made the planner's multi-threaded executor wake
  thousands of times a second once a publisher was matched: the planner used most of a core
  while idle and held the Python GIL, so its TF, timers and service answers came hundreds of
  milliseconds late. A replan then found no fresh robot pose and the goal FAILED
  (`robot pose unknown`): the cause of the flaky `test_blocked_replans_and_blind_scan_fails`.
- The inputs of `path_follower_node`, `docking_node` and `obstacle_avoidance_node` have no QoS
  event handlers either (`utils.inputs.quiet_inputs`): the same busy-wake delayed their TF, so
  `navigation/start` could refuse with `robot pose unknown` while the robot was localized.
- A replan waits up to `pose_wait_sec` for a fresh robot pose, as `go_to` and `plan` do, instead
  of failing the goal on a robot pose older than `tf_timeout_sec` at that moment.
  `planner/cancel` ends the wait.
- `package.xml` declares what the package imports: `rcl_interfaces` (the control check and the
  kinematics check), `ament_index_python` (launch) and `python3-yaml` (launch test). A test
  (`check_manifest` of dharma_utils) compares the imports with `package.xml`.
- The planner subscribes to the relative `map` instead of `/map`, so it runs under a namespace
  and two robots no longer share one map. In the root namespace the name resolves to `/map` as
  before; under `/robot1` it is `/robot1/map`. A bringup that publishes the map elsewhere
  remaps it. Every other name of the package was already relative; tests now start each node
  (and the control mux) under a namespace and check that only `/tf` and `/tf_static` stay
  global. The hook examples in `navigation_params.yaml` and in the parameter descriptions now
  use relative names (`robot/sit`), so robots that copy them call their own driver.
- A `battery` reading outside 0..1 is no longer ignored in silence: the follower warns once,
  naming the topic, and treats the reading as unknown. The new `battery_scale` (1.0) converts
  a driver's percentage (0.01 for 0..100). Before, a driver that reports 0..100 never
  triggered the low or critical battery handling.
- A final approach that times out off the goal (`approach.timeout_sec`) ends `FAILED` with
  `goal not reached: approach timeout, x m off`, never `GOAL_REACHED`; the planner then fails
  the goal. Before, the follower reported the goal reached however far off it stood. Stop
  points keep their behaviour (the robot dwells and goes on, the note names the distance).
- Planner: the `/map`, `navigation/status` and `perception/safety_scan` subscriptions each
  run in their own mutually exclusive callback group instead of the reentrant group of the
  service clients. On Jazzy with Fast DDS, the QoS event handlers of reentrant subscriptions
  woke the multi-threaded executor thousands of times a second with nothing to do, which held
  the GIL and delayed TF and the other callbacks by up to 2 s. The TF listener of
  dharma_utils is still in a reentrant group and causes the same load on its own.
- Planner: `planner/go_to` and `planner/plan` wait up to `pose_wait_sec` (2 s) for a fresh
  robot pose before refusing with "robot pose unknown" (TF lags right after LOCALIZED on a
  loaded machine); the wait runs on the services' thread, TF, status and `planner/cancel` go on
  (a cancel ends it).
- Follower: `navigation/start` waits up to `pose_wait_sec` (2 s) for the robot pose before
  refusing with "robot pose unknown"; the planner's `go_to` no longer fails at the follower when
  TF reaches it later than the planner. The wait runs outside the state lock, so the control
  loop and the inputs go on.
- Docking at shutdown: no publication after the node is destroyed (dharma_utils `run()` stops
  the executor before the shutdown hooks); the three shutdown zeros are 10 ms apart so that one
  reaches the wire with the depth-1 `COMMAND` QoS on Foxy too.
- Foxy: `use_sim_time:=` wins over a node's section of the defaults or robot files (Foxy's rcl
  applies entries under the node's name over the `/**` dict of the launch file).
- Python 3.8: no `itertools.pairwise`, no `zip(strict=)` (explicit length checks).
- numpy 1.14: avoidance sorts sectors with `kind='mergesort'` (no `'stable'` before 1.15); NaN
  ranges are masked without a RuntimeWarning.
- Node test fixtures use `compat.init` / `compat.try_shutdown`.
- Path shift deadlock: a robot held within `stop_margin` of a person before its offset still
  slides sideways toward the offset (E4 seeds 3, 7).
- Path shift: the committed offset never runs more than `max_lead` ahead of the robot, so a
  held robot does not end OFF_PATH (E4 seed 16); offsets behind a person beside the robot are
  not reachable.
- BLOCKED from the measured motion, not the command: a robot held by the mux is reported and
  replanned (E4 `beside_route` off 1, 11).
- The guard corridor is as wide as the mux's (0.05 -> 0.10 m): no planned pass is refused.
- VFH and follow-the-gap choose headings with the swept body width plus `body_margin`
  (angular inflation `asin((w + m) / d)`), never a clipped collision course.
- Reactive avoidance does not hold a dwelling robot.
- Guard geometry: the footprint at its own orientation swept along the command, widened by
  `safety.lateral_margin` once (`core/sweep.py`, shared with the mux field), on the sector
  centres the mux sees; no more rotated bounding box on sector-edge points (diagonal passes
  and people ~0.1 m beside the body were held).
- Rejoin after a back-up aims at the first route point whose straight approach is clear
  (`core/follower/rejoin.py`), turning in place onto the route heading first; with no clear
  way it stands BLOCKED and plans again every tick (E5 free: 43.7 s BLOCKED).
- Path shift: a point beyond an outer route corner keeps its distance to the corner (it was
  projected onto it with its offset from one segment's extension: a stop at a corner facing
  a wall held the robot `stop_margin` short).
- The guard holds a point the body passes within `lateral_margin` only `safety.pass_margin`
  (0.15 m, the field's `margin`, checked against the mux) short, not `stop_margin`: people
  ~0.12 m beside the route are passed again (E4 `beside_route` off 3, 8).
- Reactive avoidance on a strafing robot drives the chosen heading (the carrot pulled the
  course back toward the route, into the person); a held pull back goes on parallel to the
  route; `shared.safe_distance` 1.0 -> 1.5 m (beyond the guard's stopping reach) and
  `shared.body_margin` 0.10 -> 0.15 m (above the guard's lateral margin).

## [0.2.0] - 2026-10-23

### Added

- `core/` packages of pure Python (config, planning, path, controllers, avoidance, shift,
  follower) with unit tests; nodes on `DharmaNode` with typed, validated parameters.
- Controller and avoidance registries, open to entry points `dharma.controllers` and
  `dharma.avoidance`.
- Oriented footprint check along planned paths; radii from the robot profile.
- Follower pause reasons (`operator`, `estop`, `remote`, `localization`, `battery`),
  `navigation/start`, `stop`, `pause`, `resume` (Trigger), start / stop / inspection hooks.
- Speed profile forward pass; TF age handling (`TF_STARTING`, `TF_STALE`, `TF_CLOCK`,
  prediction of slightly old poses); 360° motion guard in every phase.
- MPPI obstacle cost from the safety scan, warm start and seed; PID anti-windup.
- In-process node tests, style test, pre-commit and the shared CI.

### Changed

- The follower publishes `control/nav_cmd_vel`, reads `control/status` and
  `localization/status` (typed messages); frames come from `robot.frames`.
- Avoidance outputs `heading_offset` (rad) and `yaw_rate_bias` (rad/s), applied the same way by
  every controller.
- Progress is searched in a window against the offset line and capped per tick; stop points are
  detected by progress and passed only when reached.
- One braking model (`dharma_utils.safety`) for path shift, speed profile and the guard.
- Routes: CSV through `dharma_utils.io`, yaw in radians, paths inside `sites_dir` only.
- Parameters renamed into sections (`speed.*`, `safety.*`, `path_shift.*`, `costmap.*`, ...).

### Fixed

- Planner radius below the robot's half diagonal; snapped goals never arriving; follower kept
  walking after a failed plan; cancel blocked behind planning; costmap kept after a parameter
  change; robot pose used without an age check; line of sight through diagonal pinches.
- Blind safety scans (0 / NaN sectors) read as free in path shift, planner and avoidance.
- No zero command when stopping or shutting down; start racing the control loop.
- Path shift speed limit ignoring the measured offset; progress jumping to a parallel leg;
  stop points skipped or triggered early while shifted; joining and final approach checked by
  the front cone only; timers running while paused.
- Unchecked numeric parameters (NaN, zero temperature, negative accelerations).
- Stop points closer than 3 cm dropped by route processing; one-point paths accepted;
  inspections of an earlier stop accepted after a restart; route markers keyed on the count.
- Avoidance smoothing slowing down braking; speed regulator integrating |ω| without reset.
- "Paused until relocalized" never resuming.

### Removed

- POI goals, `site/pois`, `MissionStatus`, `navigation/start_nav` and `navigation/pause`
  (SetBool), `path_follower.launch.py`, `obstacle_avoidance.launch.py`, ament lint tests.

## [0.1.1] - 2026-10-18

### Added

- CI builds and tests on ROS 2 Humble and Jazzy.
- `docs/` with a short overview.

### Changed

- README without product leftovers.

## [0.1.0] - 2026-10-18

### Added

- Split out of Molly (with the Pashupati history it grew from) as part of the Dharma stack.

### Changed

- Packages renamed `molly_*` → `dharma_*`; default paths under `~/dharma` and `~/.dharma`.
