<div align="center">

# dharma_control

**The control mux: the only publisher of the robot's `cmd_vel`, with AUTO and REMOTE sources, a
speed envelope, a protective field on the 360° safety scan and a latched e-stop.**

[![CI](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Pipeline](#pipeline) · [Topics and services](#topics-and-services) · [Parameters](#parameters) ·
[Launch](#launch) · [Build](#build)

</div>

---

The control mux: the **only** node that publishes the robot's `cmd_vel`. It arbitrates
navigation (AUTO) and one operator source (REMOTE), keeps every command inside the robot's speed
envelope, limits it with a protective field on the 360° safety scan (translation **and**
rotation) and holds a latched e-stop with a hardware input and re-arm after release.

## Safety architecture: two channels

This node is **channel 2**, a software safety function. It is not certified and must never be
the only protection of a robot that drives among people.

| Channel       | What                                                                                                                           | Stops the robot by                                              |
| ------------- | ------------------------------------------------------------------------------------------------------------------------------ | --------------------------------------------------------------- |
| 1 (hardware)  | e-stop buttons and, where required, a safety-rated scanner or bumper wired to the motor driver's safe torque off / brake input | cutting the drive, independently of any software                |
| 2 (this node) | speed envelope, protective field, watchdogs, latched software e-stop                                                           | publishing zero on `cmd_vel` (and streaming zero while engaged) |

Wire channel 1's state to `control/hw_estop` (Bool, true = pressed) so channel 2 latches too:
while it is pressed the software e-stop cannot be released, and after the button is released an
operator still has to release the software e-stop explicitly. Publish it at a fixed rate, not
only on change, at least 4 times per `hw_estop_timeout_sec` (10 Hz for the default 0.5 s): once
the first message arrived, silence for `hw_estop_timeout_sec` (always above 0) engages the
e-stop (`hardware e-stop signal lost`), so a dead e-stop publisher is noticed. With
`use_hw_estop: true` the signal is required from start: no message within one timeout engages
it too.

## Pipeline

```
control/nav_cmd_vel ─────────┐
control/dock_cmd_vel ────────┤
control/remote/<source>/cmd_vel ─► arbitration ─► envelope ─► pivot rate ─► pivot hold ─► health scale ─► field ─► cmd_vel
                  (mode, watchdog, e-stop latch, re-arm)       (REMOTE)      (odom TF)                    (translation, rotation,
                                                                                                         combined arc, stale/blind,
                                                                                                         release ramp)
```

- **Arbitration.** AUTO forwards `control/nav_cmd_vel` (the follower) or
  `control/dock_cmd_vel` (docking): the AUTO source that drives keeps AUTO while it commands,
  commands of the other one are ignored (a throttled warning), and it takes over once the
  first has been silent for `nav_timeout_sec`. While docking is the AUTO source that commands,
  `control/status` names it in `docking_source` (`docking`; empty otherwise). REMOTE forwards
  `control/remote/<source>/cmd_vel` of the selected source only (`remote_sources`, default
  `[handheld, dashboard]`; `navigation` and `docking` are reserved names). `control/set_mode`
  with the current mode and source is a no-op; a change publishes one zero. Unknown modes or
  sources are rejected.
- **One publisher.** Once a second the mux counts the publishers on the topic of its own
  `cmd_vel` publisher (after remapping, on Foxy too). More than one is logged as an error and
  reported on `diagnostics` (`control_mux: cmd_vel publishers`, ERROR, with the count); none
  (the mux cannot see its own publisher) is an error too. `control/status` has no field for it.
  The mux cannot stop another publisher: find and remove it.
- **Watchdog.** The active source silent for `nav_timeout_sec` / `remote_timeout_sec` gets one
  zero. All timeouts and the e-stop hold run on the **steady clock**: clock jumps and
  `use_sim_time` never disable them.
- **E-stop.** Engaged by `control/estop/engage`, `control/estop_request` (String reason),
  `control/hw_estop` or an internal error. Reasons accumulate (oldest first, no duplicates).
  Zero is published at once and streamed at `estop_hold_hz`. Mode switches are allowed while
  engaged but forward nothing. `control/estop/release` is refused while the hardware e-stop is
  pressed.
- **Re-arm.** At start, after a release and after switching to a remote source, the source is
  disarmed: it must send `rearm_neutral_count` consecutive neutral commands (every axis below
  `neutral_eps`) before anything it sends is forwarded, so a stick held during a release never
  moves the robot. Navigation and docking also re-arm by AUTO staying silent for
  `nav_timeout_sec`. The mux never calls navigation services: the follower reads
  `control/status` and pauses itself (`estop` is a sticky pause reason there, `remote` a transient one, `disarmed` while `armed` is false: it
  then sends neutral commands, so a follower started before, right after or across a respawn of
  the mux is armed and drives).
- **Envelope.** `|vx| <= max_vx`, `|vy| <= max_vy` (0 for `diff` kinematics), `|wz| <= max_wz`
  from `robot.limits`; x and y are scaled together (same heading). Any non-finite axis makes the
  command zero. With `use_health_limit`, every axis is scaled by `health/status` `speed_scale`,
  in AUTO only unless `health_in_remote` (owner: the operator drives whatever health says).
  No health status yet, or none for `health_timeout_sec` (the health monitor died), scales by
  `health_stale_scale` (0: stop) and never above the last requested scale; the mux logs a
  warning and `control/status` reports the limit in `speed_scale`, also while standing still.
- **Turn in place (REMOTE).** A legged robot walks on while it turns in place, at about the
  same speed whatever the yaw rate, so a slow turn walks a circle (the Lynx S10 creeps
  0.05-0.1 m/s: a radius of about 0.4 m at 0.3 rad/s, 0.07-0.10 m at 1.0 rad/s) that the field
  refuses in any real space; the robot turns in place only when it turns fast. With
  `field.pivot_min_rate` above 0 (default 0: off), a REMOTE turn in place (`|vx|` and `|vy|` up
  to 0.02 m/s, `|wz|` above 0.05 rad/s) slower than it goes at `pivot_min_rate` (at most
  `max_wz`, the sign kept; the small translation as sent). The rate is raised after the envelope
  and before the health scale, the protective field and the known-free rule, so they limit the
  turn the robot makes and the field view draws it: what they allow goes out, and they may still
  slow or stop it (an obstacle the body swings into, `known_free.turn_drift_rate`,
  `field.remote_degraded_speed` on a stale or blind scan, `health_in_remote`). Never raised: a
  command that translates, a turn up to 0.05 rad/s (stick noise, a stick let go), a zero (a
  source re-arming or held by the e-stop gets one from the arbitration, which counts the
  operator's own neutral commands), AUTO (navigation, docking) and the output of
  `field.release_ramp`, which grows the raised turn from the robot's yaw rate at
  `max_yaw_accel`. Below `pivot_min_rate` a turn in place has one speed: every turn above the
  deadband goes at it. `control/status` reports the field state of the raised turn (LIMITED when
  the field slowed it, also to a rate still above the operator's) and `speed_scale` against the
  operator's command (1 while the output turns at least as fast).
- <a id="pivot-hold"></a>**Position hold while turning in place** (`field.pivot_hold.enabled`,
  default false: nothing changes and the mux reads no TF). A faster turn walks a smaller circle,
  but the body still creeps (the Lynx S10: 0.09-0.10 m/s forward at 0.3 rad/s, 0.086 at 0.56,
  0.05-0.07 at 1.0; right turns also drift 0.03-0.06 m/s left). With the hold on, every turn in
  place, REMOTE and AUTO alike (the rule above, on the command after the pivot rate), translates
  back to where it began, from odometry:
  - the anchor is the base position in `robot.frames.odom` of the first pose (TF
    `robot.frames.odom` <- `robot.frames.base`, the newest) stamped at or after the turn's first
    command: a pose comes 0.1-0.3 s late, an older one shows the body before the turn;
  - each command of the turn: `(vx, vy) = gain * (anchor - base)`, rotated into the base frame at
    the heading the body has now (the pose's yaw plus `wz` over its age), less `feedforward`
    times the robot model's creep at that rate (`robot.limits.turn_forward_*`, `turn_lateral_*`,
    rate-aware with `turn_creep_fast_*`; grown in from the turn's start at `max_yaw_accel`), so
    the hold does not wait for an error; until the anchor is known the feedforward alone. Capped
    at `max_speed`; `wz` as sent, the turn's own translation (up to 0.02 m/s) replaced;
  - no correction (the plain turn) while the pose is missing, older than `max_age_sec` or
    stamped that far in the future; further than `max_offset` from the anchor (odometry off, a
    coast after driving) it gives up until the turn ends, with a warning;
  - the turn ends, and the next one anchors anew, with any other command (a translation, a zero,
    a turn within 0.05 rad/s), a mode change and every zero the mux publishes itself (watchdog,
    e-stop, mode switch). A zero stays a zero: the creep after the yaw stops
    (`turn_settle_time`) is not held.

  The held command goes through the health scale (the correction scaled too), the protective
  field and the known-free rule like any other: it translates, so the field checks its swept
  lane with the person allowance and its arc. Where the field cuts it, the plain turn is checked
  too, and the held command goes out only while it still translates and turns no slower than
  the plain one; else the plain turn does: the hold never slows or stops a turn the field
  allows. Something behind within the stop gap plus the person allowance of the correction
  (about 0.5 m behind an S10 at 0.08 m/s in REMOTE) cuts or refuses it, and the robot turns as
  without the hold. While `field.release_ramp` grows the output back after a cut, the plain
  turn grows first. `control/status` reports the field state of what goes out and
  `speed_scale` against the operator's turn.

  The pose comes late and the robot answers late, so the loop stays damped while `gain` times
  the whole delay (pose age, up to `max_age_sec`, plus the robot's command delay and response)
  stays below about 0.6: 1.0 per second up to 0.6 s; a higher gain rings after a push. A
  simulated S10 (the creep as measured, poses at 10 Hz 0.2 s late, the robot 0.1 s behind its
  commands) stays within 4 cm over 90 and 360 deg at 0.6 and 1.0 rad/s with the defaults, 3.5 cm
  with `feedforward` 0.7, and walks 10-32 cm off without the hold. The profile's creep is an
  upper bound for the safety checks, so the full model (`feedforward` 1) overcorrects.
  `max_speed` must stay above the creep it cancels (0.11 m/s on a slow S10 right turn). Every
  `field.pivot_hold.*` changes while running; switched on, the mux starts a TF listener (`/tf`
  in Python, about 1 ms of a core per message), switched off it releases it. The pose is
  odom <- base of the robot profile's frames, as every node reads it: on the S10 FAST-LIO
  (dharma_odometry), which measures the creep; the driver's leg odometry under-reads it.
- **Protective field.** AUTO always, REMOTE when `field.in_remote` (default true, with
  `field.remote_margin`). One braking model from `dharma_utils.safety`, `d = v t_r + v²/2a`,
  plus the separation term of ISO/TS 15066 speed and separation monitoring: a person walking
  toward the robot at `field.human_speed` covers `v_h (t_r + v / a)` until it stands:

  - translation: free distance of the footprint swept along the motion at its own orientation,
    widened across it by `lateral_margin` (`dharma_utils.safety`; a point already beside the body
    within the margin may be passed, not approached) minus the margin bounds the speed so that
    `v t_r + v²/2a + v_h (t_r + v/a)` fits; the follower guard uses the same code;
  - rotation: free turning angle of the footprint (`rotation_room`) minus `yaw_margin` bounds
    `|wz|` with `max_yaw_accel`;
  - combined motion: the footprint is checked along the commanded arc until standstill (reaction
    time, then proportional braking; the margin grown by the person's distance) and the command
    is scaled, keeping its curvature, until the arc is clear. The gap beyond the stop (the
    margin, the person's distance) follows the arc on (`field.arc_extension` `arc`) or goes
    straight on along the heading reached at the stop (`straight`): along the arc it swung into
    the side walls of a narrow aisle and limited a curved command whose own stopping arc was
    clear. The stopping arc is the same in both; a scaled command is checked again.

  `field.human_speed` defaults to 0.5 m/s: the static model (0) let a person walking at
  0.2 m/s brush the robot in the evaluation; 0.5 m/s covers slow walkers with a margin and keeps
  the robot able to pass people and reach stop points near objects. ISO 13855 assumes 1.6 m/s
  for a person walking toward a machine; use it where people may hurry toward the robot. The
  follower's `safety.human_speed`, `safety.lateral_margin` and `safety.pass_margin` must not
  be below the field's `human_speed`, `lateral_margin` and `margin`.

  `field.remote_creep_speed` (0: off) lets an operator creep up to an obstacle in REMOTE: below
  that speed the person's distance shrinks in proportion to the speed. With the Lynx S10 Pro's
  limits and 5 cm margins, at 0.1 m/s the robot moves on until 0.115 m from a wall ahead, where
  AUTO keeps 0.33 m. A person walking into the robot may then meet it while it still moves at
  up to that speed (faster when the scan comes later than `reaction_time` covers); AUTO always
  keeps the whole allowance. Not to be confused with `field.remote_degraded_speed`, the cap on a
  stale or blind scan.

  `field.release_ramp`: after the field cut a command (LIMITED, STOP) or the mux published a
  zero itself (watchdog, e-stop, mode switch, a dropped command), the output grows back from the
  speed the robot is estimated to have (the published outputs followed at
  `robot.limits.max_accel` up, `max_decel` down, `max_yaw_accel` for the yaw rate): at most one
  step of `max_accel` and `max_yaw_accel` above it (the time since the last command, at most
  0.1 s), never below the last output, keeping its direction and curvature. A brief cut (a
  point flickering in the lane, a stale scan) gives the speed back almost at once; after a stop
  the robot starts again from standstill, also after the neutral commands that re-arm a source.
  Every reduction passes at once, and the field checks the grown command again (straight on, a
  slower curve is not always clear). `control/status` reports the growing output in
  `speed_scale`, and the field state of the whole command (of the grown one when the field cuts
  that).

- **Scan validation.** `perception/safety_scan` is accepted only in `robot.frames.base` with
  full-circle coverage; it is STALE when invalid, not received for `field.scan_timeout_sec`
  (monotonic) or its stamp is older than `field.scan_max_age_sec` (or more than
  `field.scan_clock_tolerance_sec` in the future). Any blocked or NaN sector makes it BLIND.
  AUTO: STALE or a fully BLIND scan -> zero. With some sectors without data (one of two
  LiDARs silent, a 270° scanner) AUTO is limited by the seen sectors as usual, and a command
  whose braking arc would take the body into a sector without data is stopped as a whole: the
  side of the body that leads the translation never enters one, and elsewhere a turn may swing
  the body, its corners above all, up to `blind.turn_margin_m` (0.10 m, per robot) into one.
  With the rear silent AUTO drives forward and turns but does not back up, at any speed: a
  command whose braking distance is shorter than the gap to the unseen points plus one step
  (8 cm) also has its translation checked straight over those 8 cm. The field reports BLIND
  while it does. The points without data and the arc are those of the follower's guard
  (dharma_navigation), so the follower plans no such motion the field refuses, as long as its
  `blind.turn_margin_m` is not wider than the mux's. While sectors are blind, the holonomic
  follower turns only in place at the corners of the route (owner decision 2026-12-07, option
  b), so the side that leads its translation stays the front and the field lets the route
  finish (dharma_navigation, `test_blind_with_mux.py`). REMOTE: the fastest point of the body is
  capped at `field.remote_degraded_speed` (a value above the robot's fastest point, up to 10 m/s,
  caps nothing); obstacles in the sectors it sees still limit it (with
  `field.in_remote`), sectors without data do not: a blind or stale scan slows REMOTE, it never
  freezes it (owner, 2026-12-09). With `field.remote_unseen_hold: true` a sector without fresh
  data counts as blocked (S9): the robot translates only toward sectors it sees, it turns in
  place only while no corner of the body swings into such a sector, and with a fully blind or
  a stale scan it does not move at all. With `field.in_remote: false` REMOTE is only capped.
- **REMOTE obstacle avoidance switch.** `field.in_remote` is the per-robot switch for robots
  without rear coverage, and it can be changed while the mux runs
  (`ros2 param set /control_mux_node field.in_remote false`). Off, REMOTE ignores the safety
  scan: neither obstacles nor blind or stale sectors limit it, a stale or blind scan still caps
  the fastest point of the body at `field.remote_degraded_speed`, and the e-stop, the speed
  envelope, the health limit, the watchdog of the operator source and AUTO stay unchanged.
  Every change is logged as a warning (off at start too). While it is off, `diagnostics`
  carries `control_mux: remote obstacle avoidance` at WARN once a second (OK while on), and
  `control/status` reports `FIELD_OFF` in REMOTE while the scan is fresh.
- <a id="known-free"></a>**Known-free rule** (`known_free.enabled`, default off: nothing
  changes). A sector of the safety scan without a return reads free (`range_max`), also where
  no sensor looks at all (the slab beside a robot with LiDARs only at the front and the rear).
  With the rule on, the mux subscribes `perception/safety_unseen` (`dharma_interfaces/SectorScan`
  in the layout of the safety scan; lidar_sector_node publishes it with `visibility.enabled`):
  per sector, the distance from `base_link` at which space stops being known free (observed now
  or seen free within perception's `visibility.seen_free_sec`), `>= range_max` where it is known
  free throughout. After the field (its semantics and the app's sizes unchanged), every command
  is limited by `dharma_utils.safety.known_free_limit`, the function the follower's guard uses:
  the unseen boundary is a phantom person under the field's separation model
  (`field.human_speed`, `known_free.margin`); a translation whose braking sweep still enters
  unseen space is capped at `known_free.unseen_speed` (ISO 3691-4:2023 4.8.2.1 e) i): at most
  0.3 m/s in a direction where detection cannot stop the robot before contact; 0 refuses it);
  a turn is slowed so the swept body (its `robot.body.boxes` parts too) enters unseen space by at
  most `known_free.turn_margin` (a 10° turn of an 0.84 m body sweeps about 4 cm beside it), and
  a moving turn so its braking arc keeps to that. A legged body also wanders while it turns in
  place (`robot.limits.turn_drift`, 0.11-0.22 m on the S10): with `known_free.turn_drift_rate`
  above 0, a turn whose body grown by that drift would sweep into unseen space goes at most at
  that rate (a slow drift, not a stop; at 0 the drift is not checked against unseen space and
  the body can wander up to `turn_drift` into it, at about `turn_drift_rate` times the body
  radius). A body that walks on while it turns in place (`robot.limits.turn_forward_left`
  / `turn_forward_right`, `turn_lateral_left` / `turn_lateral_right`, `turn_settle_time`) is
  swept about its sampled turn centres, here as in the field's own turn check
  (`dharma_utils.safety.turn_rate`): no slower than 0.3 rad/s, the drift rate included, and a
  cut turn checked again at its own rate (with `robot.limits.turn_creep_fast_rate` each rate
  about its own circle, its ramp-up and braking swept). The turn margin is kept from the
  `robot.body.boxes` parts too, not from the footprint box alone. With
  `known_free.turn_unseen_cap` (off by default) a turn whose sweep enters unseen space is capped
  as a translation is, not refused: at the rate whose fastest swept point (the body's reach
  radius plus its creep) moves at `known_free.unseen_speed`, `known_free.turn_drift_rate` at
  most (S10, 0.3 m/s: about 0.38 rad/s left, 0.32 right; the creep takes the rest), never above
  the turn asked for; seen obstacles stay with the field. Speed caps, never a refusal of all
  motion: space unseen right from the body slows the robot, it does not hold it. REMOTE keeps
  the rule with `field.in_remote` and `field.unseen_in_remote` (default true). An invalid
  `safety_unseen` (a NaN or 0 range) counts as unseen everywhere, never as an obstacle. Missing
  or older than the safety scan by more than `known_free.max_age_sec` (0.5 s), the rule is
  inactive: a warning every 5 s and `control_mux: known-free rule` at WARN on `diagnostics`
  (OK while active; never ERROR, never a stop by itself); an invalid `safety_unseen` is a WARN
  there too. `health/status` (what the app shows) does not read `diagnostics`: a profile with
  the rule on also adds `perception/safety_unseen:5:0.5` to dharma_health's `sensors.topics`,
  a WARN while it is missing or old that never lowers the speed (no `degradation.rules` entry
  for it). The follower applies the same rule
  (dharma_navigation `known_free.*`): set both alike. Acceptance tests for a profile (ISO
  3691-4 5.2): test piece A, a black cylinder of 200 mm lying on the floor, and test piece B, a
  black cylinder of 70 mm standing, left, centre and right of the path, in front of, behind and
  beside the robot (every direction of travel); the robot stops before contact.
  Not modelled by the mux: the motion the robot makes beyond the command (it reads no
  odometry but for [`field.pivot_hold`](#pivot-hold)). A legged robot coasts 0.3-0.4 m after a
  zero command and creeps or drifts while it slides or turns; set `robot.limits.max_decel` and
  `robot.limits.reaction_time` so that `stopping_distance(v)` covers the measured coast at the
  speeds driven (every separation and known-free calculation of the mux and the follower uses
  them), and use the follower's `safety.check_measured`. The cost of the rule is about 0.2 ms
  for a translation and 0.5-1.2 ms for a turn or an arc on an x86 core (S10 footprint with its
  guard bars, slab unseen); sectors narrower than 2° are merged into about 180 rays.
- **Field sizes floor** (`field.min_gap`, default 0: off). Above 0, `field.margin`,
  `field.lateral_margin` and the REMOTE stop gap (`field.remote_margin` plus the protective
  distance at `field.min_speed`) are never smaller than it; `field.min_yaw_gap` (rad, default
  0: off) floors `field.yaw_margin` the same way. A smaller size, from the robot files or the
  app (`field_size`), is raised to the floor and logged at WARN; `settings` of the field view
  shows the sizes in use and, while one is raised, `raised` (`{name: [given, used]}`). Set it to the LiDAR self-filter band plus 1-2 cm, so no gap of the field is
  hidden in the band.
- <a id="static-obstacles"></a>**Static and moving obstacles** (`field.static_enabled`, default
  false: off, every obstacle is moving as before). Perception publishes
  `perception/safety_moving` with every safety scan: the same header and sectors, each range the
  nearest obstacle that is not known to be static (BLOCKED copied), so never nearer than the
  scan. A sector whose scan range is nearer has a static obstacle there, and, nearer than
  `range_max`, a moving one at the moving range behind it. The mux uses it only with the very
  scan it belongs to: the same stamp, frame and sectors, received within
  `field.scan_timeout_sec`, no sector nearer than the scan, the same blocked sectors. Missing,
  late, of another scan or broken, every obstacle counts as moving, exactly as with the feature
  off (a broken one is logged; `control_mux: static obstacles` on `diagnostics` is WARN while no
  scan was split within a second, OK while they are). Between a scan and its `safety_moving`
  (both sent at once) a command may meet the scan alone: then the field is today's for it.
  - **Moving obstacles keep every rule**: the person allowance of `field.human_speed`, `margin`
    / `remote_margin`, `lateral_margin`, `min_gap`, the stop zone, the known-free rule, the
    turn room, and the follower's guard and emergency cone (dharma_navigation) as before.
  - **Static obstacles are passed closer**: no person allowance (the separation is the robot's
    own stop: `reaction_time` and `max_decel`), `field.static_margin` instead of the mode's gap
    ahead and `field.static_lateral_margin` instead of `lateral_margin` beside the swept path,
    in the translation and along the arc of a curved command (with `arc_extension: straight` a
    cut curve fits both kinds). Each is at most the moving size and negative (the default)
    means the moving size. `field.static_min_gap` floors both (negative: `field.min_gap`); a
    smaller size is raised and logged like `min_gap`'s. A turn in place keeps its room for
    static obstacles too: `robot.limits.turn_drift`, `turn_front_clearance` and `yaw_margin`
    are the body's own motion and the self-filter band, not a person.
  - **Speed cap near static obstacles**: a "static" obstacle can be a person standing still
    (a child) who suddenly moves. While the nearest static point is within
    `field.static_slow_distance` (0.5 m) of the body or one of its `robot.body.boxes` parts, the
    translation is capped at `field.static_slow_speed` (0.3 m/s; the whole command is scaled,
    the curve kept; a turn in place is not capped). The cap ends as soon as no static point is
    that close. At 0.3 m/s the robot stops within `0.3 * reaction_time + 0.09 / (2 max_decel)`
    (0.24 m on the Lynx S10 Pro) of a standing person who starts to walk, before the person
    allowance of a moving obstacle applies to them.
  - **Keep the static sizes beyond the LiDAR self-filter band** (`lidar_sector_node`
    `filter.self_margin`, `self_margin_side`) by 1 cm, as `margin` and `lateral_margin`: an
    obstacle inside the band is filtered out as the robot itself, so a static wall the field
    lets come closer than the band disappears from the scan (dharma_bringup's profile check
    reports such a static size while `field.static_enabled` is on). On the Lynx S10 Pro
    (bands 0.05 m) that is 0.06 m for both. The gain is mostly the person allowance: the field
    lets the robot on until 0.07 m before a static wall ahead of its guard (0.35 m for a moving
    one) in AUTO, 0.06 m in REMOTE (0.115 m), and a 0.3 m/s, 0.15 rad/s curve along static walls
    fits a 0.72 m aisle (0.80 m); beside the body it is 1 cm (0.585 m instead of 0.605 m
    straight on). A narrower band (perception) lets the static sizes go narrower with it.
  - **What else stops or slows the robot next to a static obstacle**: the speed cap above; the
    turn room; the known-free rule (`known_free.unseen_speed` where space is not known free,
    e.g. the slab beside the S10 no head sees); `field.min_speed`; in AUTO the follower's
    guard (`path_follower_node` `safety.*`, which knows no static obstacles yet), its path
    shift, and `obstacle_avoidance_node`'s emergency cone on `perception/sector_scan`: anything
    within `shared.emergency_distance` of the leading edge inside `shared.emergency_cone_deg`
    raises EMERGENCY (held, then the retreat backs off), static or not. A point beside the body
    never lies in that cone while `sin(cone / 2) * (edge + emergency_distance)` stays within the
    half width (0.229 m against 0.23 m on the S10 with 40° and 0.25 m: a static wall in a tight
    gap beside the body does not raise EMERGENCY; a cone of 42° or more would let its 1° sectors
    see such a wall).
- <a id="field-view"></a>**Field view.** `control/field_view` (`std_msgs/String`, one JSON
  object) shows the field to an operator: the mux builds it at 2 Hz only while someone
  subscribes (dharma_bridge for the app), from the newest gated command (or a standing robot
  when none is fresh in this mode) and the newest scan view, and publishes nothing otherwise.
  A failure there is logged and never engages the e-stop. The field is speed and separation
  monitoring, not fixed zones, so the view draws its translation part for that command, in
  `robot.frames.base` and metres (cm precision): `stop` is the distance beyond the footprint
  where an obstacle stops the motion (the margin plus the protective distance at
  `field.min_speed`), `limited` where it slows the commanded `speed` (the protective distance
  at that speed; equal to `stop` while standing). `stop_zone` and `limited_zone` are polygons
  (counter-clockwise `[x, y]`): the footprint, widened by `field.lateral_margin` across the
  motion, swept along `heading` (rad, `null` while standing or only turning) by those
  distances, or, standing, the footprint grown by them all around with rounded corners.
  `points` are the safety scan's obstacle points `[x, y, level]`: level 2 inside the stop
  zone, 1 inside the limited zone, 0 elsewhere; while turning, the points in the ring the body
  sweeps are at least 1. With `field.static_enabled` and a fresh `perception/safety_moving`
  used for the view, `static` is a list of booleans parallel to `points` (same length and
  order; true: a static obstacle, its level against the static sizes without the person
  allowance, so a static point beside the lane can be level 0 inside `stop_zone`); without
  them the key is left out. `points` then also holds the moving obstacles behind static ones
  (further out in the same sector). `blind` lists the centres (rad) of the sectors without data and
  `sector` their width. `state` is the field word of `control/status` (`off`, `clear`,
  `limited`, `stop`, `stale`, `blind`); while it is `off` or `stale` the zones are empty and
  every point is level 0. Turns and curved commands are checked by the field as a whole (the
  arc, the turning room), so a point outside both zones can still slow a curve: the state
  says what the field did, the levels where the obstacles are.
  `settings` holds the sizes the field uses now: `margin`, `remote_margin`, `lateral_margin`,
  `yaw_margin` (m, rad) and `in_remote`, and `raised` while a floor raised one of them. Curved
  commands are checked for the body and every part of `robot.body.boxes` (sensor guards).
- **Sizes while running.** `field.margin`, `field.remote_margin`, `field.lateral_margin` and
  `field.yaw_margin` can be changed while the mux runs (`ros2 param set`, or the app through
  dharma_bridge's `field_size`); the next command uses them, each change is logged at WARN with
  the old values. The follower's guard keeps the values it read at its start: a field set wider
  than the guard stops the robot before the follower avoids. `field_size` keeps them in the
  robot's tuning file, which the bringup reads at start; a `ros2 param set` lasts until the mux
  restarts.
- **Command type.** `cmd_vel` is a `geometry_msgs/Twist` by default. With
  `robot.driver.cmd_vel_type: twist_stamped` it is a `geometry_msgs/TwistStamped`, stamped with
  the node clock at publishing and in `robot.frames.base`, for drivers that take only stamped
  commands. Commands, zeros, the e-stop stream and the shutdown zeros all go out in that one
  type.
- **Fail-safe.** An exception in any callback engages the e-stop (`internal error`) and
  publishes zero; on shutdown the node publishes zero three times. Safety parameters are
  read-only at runtime and validated at start: the node refuses to start on a bad value.

## Topics and services

| Interface                                       | Type                                       |                                                                                                                   |
| ----------------------------------------------- | ------------------------------------------ | ----------------------------------------------------------------------------------------------------------------- |
| `cmd_vel`                                       | `geometry_msgs/Twist` or `TwistStamped`    | out: the robot's command (the only publisher), in the type of `robot.driver.cmd_vel_type`                         |
| `control/status`                                | `dharma_interfaces/ControlStatus`, latched | mode, remote and docking source, e-stop, reasons, armed, field, clearance, speed scale; on change, at `status_hz` |
| `control/field_view`                            | `std_msgs/String`, JSON                    | out, 2 Hz while subscribed: the field's zones and the points that limit it ([Field view](#field-view))            |
| `control/nav_cmd_vel`                           | `geometry_msgs/Twist`                      | in: navigation (AUTO)                                                                                             |
| `control/dock_cmd_vel`                          | `geometry_msgs/Twist`                      | in: docking (AUTO)                                                                                                |
| `diagnostics`                                   | `diagnostic_msgs/DiagnosticArray`          | out, 1 Hz: `control_mux: cmd_vel publishers`, ERROR with the count when another node publishes on `cmd_vel`       |
| `control/remote/<source>/cmd_vel`               | `geometry_msgs/Twist`                      | in: one per `remote_sources` entry (REMOTE)                                                                       |
| `perception/safety_scan`                        | `dharma_interfaces/SectorScan`             | in: 360° scan in the base frame; best effort, queue of one (`SENSOR_LATEST`): the newest scan counts              |
| `perception/safety_moving`                      | `dharma_interfaces/SectorScan`             | in, with `field.static_enabled`: the safety scan without known static obstacles ([Static](#static-obstacles))     |
| `control/estop_request`                         | `std_msgs/String`                          | in: engage with a reason                                                                                          |
| `control/hw_estop`                              | `std_msgs/Bool`                            | in: hardware e-stop state, true = pressed                                                                         |
| `health/status`                                 | `dharma_interfaces/HealthStatus`           | in, with `use_health_limit`                                                                                       |
| `/tf`, `/tf_static`                             | `tf2_msgs/TFMessage`                       | in, with `field.pivot_hold.enabled`: odom <- base for the [pivot hold](#pivot-hold)                               |
| `control/set_mode`                              | `dharma_interfaces/SetMode`                | `auto`, or `remote` with a source (empty: the first)                                                              |
| `control/estop/engage`, `control/estop/release` | `std_srvs/Trigger`                         | engage; release (refused while the hardware e-stop is pressed)                                                    |

## Parameters

All read-only at runtime; defaults and docs in [config/control_params.yaml](config/control_params.yaml).
The Dharma console's menuconfig ([dharma_console](../../system/dharma_console))
lists them too (`console.py`, entry point `dharma.console`).

| Parameter                                                                            | Default                 |                                                                                                                                                                                                               |
| ------------------------------------------------------------------------------------ | ----------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `mode`                                                                               | `auto`                  | mode at start                                                                                                                                                                                                 |
| `remote_sources`                                                                     | `[handheld, dashboard]` | operator sources                                                                                                                                                                                              |
| `nav_timeout_sec`, `remote_timeout_sec`                                              | 0.5, 0.3 s              | watchdog per source                                                                                                                                                                                           |
| `estop_hold_hz`                                                                      | 10                      | zero stream while engaged                                                                                                                                                                                     |
| `rearm_neutral_count`, `neutral_eps`                                                 | 3, 0.01                 | re-arm after a release                                                                                                                                                                                        |
| `use_hw_estop`, `hw_estop_timeout_sec`                                               | false, 0.5 s            | engage when `control/hw_estop` is silent (from start with `use_hw_estop`, else once heard)                                                                                                                    |
| `use_health_limit`, `health_timeout_sec`, `health_stale_scale`                       | false, 3 s, 0           | health speed scale; without fresh health: `health_stale_scale` (0: stop)                                                                                                                                      |
| `health_in_remote`                                                                   | false                   | the health speed scale limits REMOTE too                                                                                                                                                                      |
| `status_hz`                                                                          | 2                       | `control/status` period                                                                                                                                                                                       |
| `field.in_remote`                                                                    | true                    | REMOTE obstacle avoidance; changeable while running                                                                                                                                                           |
| `field.margin`, `field.remote_margin`                                                | 0.15, 0.10 m            | gap kept to obstacles                                                                                                                                                                                         |
| `field.lateral_margin`, `field.yaw_margin`                                           | 0.10 m, 0.10 rad        | swept path width, turning margin                                                                                                                                                                              |
| `field.human_speed`                                                                  | 0.5 m/s                 | assumed speed of a person walking toward the robot (ISO/TS 15066 separation)                                                                                                                                  |
| `field.arc_extension`                                                                | `arc`                   | the gap beyond a curved command's stop: along its arc or `straight` on (narrow aisles)                                                                                                                        |
| `field.remote_creep_speed`                                                           | 0 m/s (off)             | REMOTE below this speed: the person allowance shrinks with the speed (creeping up to an obstacle)                                                                                                             |
| `field.release_ramp`                                                                 | false                   | after a field cut or a stop of the mux the output grows back from the robot's speed at `max_accel`, `max_yaw_accel`                                                                                           |
| `field.steer_straight`                                                               | false                   | a steering command (it moves more than it turns) is checked along its arc only, not as a turn in place; when the turn does not fit but the lane straight on is clear it drives straight on (narrow corridors) |
| `field.min_speed`, `field.min_yaw_rate`                                              | 0.02 m/s, 0.05 rad/s    | slower allowed motion stops                                                                                                                                                                                   |
| `field.remote_degraded_speed`                                                        | 0.15 m/s                | REMOTE with a stale or blind scan                                                                                                                                                                             |
| `field.remote_unseen_hold`                                                           | false                   | REMOTE never moves toward sectors without data (S9)                                                                                                                                                           |
| `field.scan_timeout_sec`, `field.scan_max_age_sec`, `field.scan_clock_tolerance_sec` | 0.5, 0.5, 0.1 s         | scan freshness                                                                                                                                                                                                |
| `field.min_gap`                                                                      | 0 m (off)               | floor of `margin`, the REMOTE stop gap and `lateral_margin`; smaller sizes, from the app too, are raised with a warning                                                                                       |
| `field.min_yaw_gap`                                                                  | 0 rad (off)             | floor of `yaw_margin`; a smaller one, from the app too, is raised with a warning                                                                                                                              |
| `field.unseen_in_remote`                                                             | true                    | with `known_free.enabled` and `field.in_remote`, REMOTE keeps the known-free rule too                                                                                                                         |
| `field.pivot_min_rate`                                                               | 0 rad/s (off)           | REMOTE: a turn in place slower than this goes at it (at most `max_wz`), before the health scale, the field and the known-free rule check it                                                                   |
| `field.pivot_hold.enabled`                                                           | false                   | REMOTE and AUTO: a turn in place translates back to where it began, from TF odom <- base ([Pivot hold](#pivot-hold)); changeable while running                                                                |
| `field.pivot_hold.gain`, `field.pivot_hold.max_speed`                                | 1.0 1/s, 0.15 m/s       | correction speed per metre the body moved from where the turn began; its cap, the feedforward included                                                                                                        |
| `field.pivot_hold.feedforward`                                                       | 0.5                     | share of the robot model's creep (`turn_forward_*`, `turn_lateral_*`) commanded against it from the turn's start (0: feedback alone)                                                                          |
| `field.pivot_hold.max_age_sec`, `field.pivot_hold.max_offset`                        | 0.3 s, 0.3 m            | an older odom pose: the plain turn; further from where the turn began: no hold until it ends (warned)                                                                                                         |
| `field.static_enabled`                                                               | false                   | `perception/safety_moving` splits the obstacles: static ones get the static sizes and no person allowance ([Static and moving obstacles](#static-obstacles))                                                  |
| `field.static_margin`, `field.static_lateral_margin`                                 | -1, -1 m (moving sizes) | gap kept to a static obstacle ahead and extra width of the swept path at one; at most the moving sizes, negative: them; changeable while running                                                            |
| `field.static_min_gap`                                                               | -1 m (`min_gap`)        | floor of the static sizes; smaller ones are raised with a warning                                                                                                                                             |
| `field.static_slow_distance`, `field.static_slow_speed`                              | 0.5 m, 0.3 m/s          | while a static obstacle is within the distance of the body, the translation is capped at the speed (a person standing still may move; 0 m: no cap)                                                           |
| `known_free.enabled`                                                                 | false                   | limit every command to space observed now or seen free lately (`perception/safety_unseen`)                                                                                                                    |
| `known_free.unseen_speed`                                                            | 0.3 m/s                 | fastest translation whose braking sweep enters unseen space (ISO 3691-4 4.8.2.1 e) i): at most 0.3)                                                                                                           |
| `known_free.turn_margin`, `known_free.margin`                                        | 0.04 m, 0 m             | how far a turn may swing the body into unseen space; gap kept to it besides the phantom person allowance                                                                                                      |
| `known_free.max_age_sec`                                                             | 0.5 s                   | `safety_unseen` older than the safety scan by more: the rule is inactive (WARN)                                                                                                                               |
| `known_free.turn_drift_rate`                                                         | 0 rad/s (off)           | fastest turn while unseen space lies within `robot.limits.turn_drift` of the body                                                                                                                             |
| `known_free.turn_unseen_cap`                                                         | false                   | a turn whose sweep enters unseen space goes at `unseen_speed` at its fastest point (`turn_drift_rate` at most), not refused                                                                                   |
| `blind.turn_margin_m`                                                                | 0.10 m                  | AUTO with sectors without data: how far a turn may swing the body into them                                                                                                                                   |
| `robot.*`                                                                            | product robot profile   | footprint, `limits` (max_vx, max_vy, max_wz, max_decel, max_yaw_accel, reaction_time), kinematics, `frames.base`, `driver.cmd_vel_type`                                                                       |

Measure `robot.limits.max_decel`, `max_yaw_accel` and `reaction_time` on the robot (worst case:
floor, payload, battery) before it drives on its own. The mux does not start until the robot
parameters set `robot.base_height`, every `robot.footprint.*` and every `robot.limits.*`: their
defaults are placeholders, and the error names each field that is missing. Such a
configuration error ends the launch (exit code 78) instead of a respawn loop.

## Launch

```bash
ros2 launch dharma_control control.launch.py robot_params:=<robot.yaml> [params_file:=<yaml>]
ros2 service call /control/set_mode dharma_interfaces/srv/SetMode "{mode: remote, source: handheld}"
ros2 service call /control/estop/engage std_srvs/srv/Trigger
ros2 service call /control/estop/release std_srvs/srv/Trigger
```

Arguments: `params_file`, `robot_params`, `use_sim_time`, `log_level`, `cmd_vel_topic` (remaps
the robot command, default `cmd_vel` in the namespace); empty arguments override nothing, a set
`use_sim_time` wins over the files on every distro. `use_sim_time` takes true / 1 / yes / on or
false / 0 / no / off; another word, or a `robot_params` or `params_file` that does not exist,
stops the launch with an error. The node respawns if it dies (Humble and
Jazzy; on Foxy it stays down); the robot driver must stop on its own command timeout meanwhile
(channel 1).

The defaults key the mux section `/**/control_mux_node`, so the launch file works inside a
`PushRosNamespace` group: the mux then runs as `/<namespace>/control_mux_node` and still reads
them (on Foxy, which matches only `/**` and the full name, the launch file hands the node a copy
of every file). rcl keeps one section per name across the files (defaults, then `robot_params`,
then `params_file`), a later file's values laid over the earlier ones of the same name, and
applies the sections that match the node in the order their names first appear. The defaults
name an empty `/**` first and `/**/control_mux_node` second, so on Foxy, Humble and Jazzy the
order is fixed whatever the file order: `/**`, then `/**/control_mux_node`, then the node's full
name (`/control_mux_node`, `/robot1/control_mux_node`; the bare `control_mux_node` is the full
name at the root and matches nothing in a namespace). A later section wins; for the same section
the later file wins. So:

- To override a default, write it under the node's full name. That beats every other section
  in any file, and in `params_file` it beats `robot_params`.
- A `/**/control_mux_node` entry beats the defaults and `/**`, but loses to the node's full or
  bare name in any file, an earlier one too.
- A `/**` entry (the robot profile) never changes a value that the defaults or a node section
  set; it only adds the values they leave out (`robot.*`).

A set `use_sim_time` wins over every file. On Foxy, one file must not name the mux both as
`/**/control_mux_node` and by its full name: the launch stops with an error.

## Tests

`test/unit` (core, no ROS), `test/ros` (in-process node), `test/test_style.py`:

```bash
colcon test --packages-select dharma_control && colcon test-result --verbose
```

## Build

Needs [`dharma_utils`](../../core/dharma_utils) and
[`dharma_interfaces`](../../core/dharma_interfaces), in the same workspace.

```bash
cd Dharma                          # the hub workspace: the stack is in src/dharma
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to dharma_control
colcon test --packages-select dharma_control && colcon test-result --verbose
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one folder per part in the hub:
[utils](../../core/dharma_utils) ·
[interfaces](../../core/dharma_interfaces) ·
[odometry](../../estimation/dharma_odometry) ·
[localization](../../estimation/dharma_localization) ·
[perception](../../perception/dharma_perception) ·
[mapping](../../estimation/dharma_mapping) ·
[navigation](../dharma_navigation) ·
**control** ·
[neupan](../dharma_neupan) ·
[health](../../system/dharma_health) ·
[console](../../system/dharma_console) ·
[bringup](../../system/dharma_bringup) ·
[bridge](../../system/dharma_bridge) ·
[rviz](../../tools/dharma_rviz) ·
[sim](../../tools/dharma_sim).

A robot runs a Dharma release (a checkout of a hub tag) with its own config folder
and passes its robot values in its own parameter files, on top of the package defaults in
`config/`. Releases follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_control is released under the [Apache License 2.0](LICENSE).
