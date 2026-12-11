<div align="center">

# dharma_navigation

**Path finding and following for legged and wheeled robots: an A\* planner with an oriented
footprint check and replanning, taught routes, a path follower that slides around people,
reactive avoidance and docking.**

[![CI](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Nodes](#nodes) · [Launch](#launch) · [Build](#build)

</div>

---

Path finding and path following, robot-agnostic: an A\* planner on the site map with an oriented
footprint check, a route loader for taught routes, a path follower with six controllers, path
shift around obstacles, stop points and a safety supervisor, and reactive obstacle avoidance.
Footprint, kinematics, limits and frames come from the shared `robot.*` parameters
(`dharma_utils.robot.RobotProfile`); nothing robot-specific is in the code. The nodes that move
the robot (`path_follower_node`, `docking_node`) do not start until the robot parameters set
`robot.base_height`, every `robot.footprint.*` and every `robot.limits.*`: their defaults are
placeholders, and the error names each field that is missing. The planner, the route loader and
obstacle avoidance start on the defaults. A node that refuses its configuration at start exits
with code 78, and `navigation.launch.py` then shuts the launch down instead of respawning it.

Navigation never publishes the robot's `cmd_vel`: the follower writes `control/nav_cmd_vel` and
docking writes `control/dock_cmd_vel`, both for the control mux of
[`dharma_control`](../dharma_control) (the only publisher of `cmd_vel`, with the speed envelope,
protective field and e-stop). The follower pauses itself while `control/status` reports the e-stop
(sticky, cleared by `navigation/resume`) or REMOTE mode.

**Kinematics: omni and diff only.** `robot.kinematics` is `omni` (vx, vy, wz: legged and
omnidirectional bases) or `diff` (vx, wz: differential drive). Ackermann and other car-like
bases are not supported: the final approach, docking, detours and backing up turn in place.
With `controller` and `avoidance_mode` left empty (the default) the follower takes
`holonomic` and `path_shift` on an omni robot, `pure_pursuit` and `reactive` on a diff robot.
`path_shift` slides sideways and is refused on a diff robot, at start and on
`ros2 param set`. An unknown `avoidance_mode` is refused the same way, with the registered
modes in the message.

## Nodes

| Node                      | Role                                                                                                                                                      |
| ------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `planner_node`            | `planner/go_to {x, y, yaw}`: plan on `map`, hand the path to the follower (`navigation/set_path`, `navigation/start`), replan around blockages            |
| `path_loader_node`        | `navigation/load_path`: read a route CSV inside `sites_dir`, resample and smooth it (stop points never move), publish it latched                          |
| `path_follower_node`      | follow the route: join it, follow, final x / y / yaw approach, stop points, pause reasons, publishes `control/nav_cmd_vel`                                |
| `obstacle_avoidance_node` | a reactive policy on `perception/sector_scan` around the direction of travel -> `navigation/avoidance` (heading offset, speed scale, emergency stop)      |
| `docking_node`            | `docking/dock`: centre on the dock tag (TF), move to the docked pose, settle, engage and start charging (robot hooks); `docking/undock`, `docking/cancel` |

```
planner/go_to ─► planner_node ─► navigation/set_path ─┐
navigation/load_path ─► path_loader_node ─► navigation/waypoints ─┤
                                                      ▼
perception/safety_scan, navigation/avoidance ─► path_follower_node ─► control/nav_cmd_vel ─► control_mux_node ─► cmd_vel
control/status, localization/status, battery ─┘
```

## Layout

The nodes are thin: parameters, topics, services, conversions. Everything else is pure Python in
`core/` (no ROS imports, unit-tested without ROS):

| Module                  | What                                                                                                                                  |
| ----------------------- | ------------------------------------------------------------------------------------------------------------------------------------- |
| `core/config/`          | one configuration dataclass per node (`dharma_utils.config.param`: ranges, units, docs, read-only safety values)                      |
| `core/planning/`        | costmap (radii from the footprint), oriented footprint check, A\*, line of sight, `Planner`, goal session                             |
| `core/path/`            | `Route`, processing (dedupe, resample, smooth, anchors), progress (windowed, monotonic), speed profile                                |
| `core/controllers/`     | `PathController` + registry `dharma.controllers`: holonomic, pure_pursuit, pid, lqr, stanley, mppi                                    |
| `core/avoidance/`       | `AvoidancePolicy` + registry `dharma.avoidance`: braitenberg, vfh, potential_field, follow_gap; smoothing                             |
| `core/avoidance_modes/` | `AvoidanceMode` + registry `dharma.avoidance_modes`: path_shift, reactive, off (how the tracker passes obstacles)                     |
| `core/shift/`           | path shift: Frenet corridor test (corner-aware), reachable offset choice, committed offset, slide, speed limit                        |
| `core/follower/`        | `Follower.tick(inputs) -> Decision`: states, transitions, tracker, supervisor (measured stall), guard, shaper, stops, back-up, rejoin |
| `core/docking/`         | `Docking.tick(inputs) -> DockDecision`: tag geometry and dock estimate, centring / approach law (omni, diff), hook phases, retries    |
| `utils/`                | ROS side: conversions, markers, async service calls, follower hooks, outputs and pose source, goal inputs, the mux field check        |

A product adds a controller or an avoidance policy without forking: subclass `PathController`
or `AvoidancePolicy` (with a `Config` dataclass) and register it under the entry point group
`dharma.controllers` / `dharma.avoidance` in its `setup.py`; its parameters appear as
`<name>.*` on the follower (a controller) or on `obstacle_avoidance_node` (a policy).
[dharma_neupan](../dharma_neupan) adds the controller `neupan` (NeuPAN) this way.

A controller is built with `ControllerLimits`: the robot's `max_vx`, `max_vy` (0 unless it
strafes), `max_wz`, `max_accel`, `max_decel`, its body (`front`, `rear`, `half_width` of
`robot.footprint`) and the control period. Each tick gets a `TrackRequest`: route, progress,
pose (map frame), the speed of the profile, the path shift offset, `obstacles` (the 360 deg
safety scan's points in the robot frame, the points standing for directions without data
included) and `unseen` (those last points alone). Besides `compute(request) -> Command`, a
controller from another package may use these hooks:

- `avoids` (class attribute, default False): it passes obstacles itself from
  `request.obstacles`, as a local planner does. The tracker then runs no path shift and no
  reactive bending for it whatever `avoidance_mode` says, and the follower does not wait for
  `navigation/avoidance` (an emergency it reports still holds the robot). The follower's guard,
  the supervisor and the control mux with its protective field check its commands as any.
- `unavailable()` (class method, default None): why it cannot run on this computer, e.g. a
  missing library. Such a controller is not offered on `navigation/controller`, and the
  follower refuses it as `controller` with that reason.
- `planned`: the poses it plans to drive next, an (N, 2) array in the map frame, or None
  (cleared by `reset()`); published on `navigation/controller_plan` while a route runs.
  `mppi` gives its best rollout.
- `status`: a small dict of JSON values (numbers, text, booleans, None) or None, published in
  `navigation/controller`; the bridge reports it under the controller's name.
- `lane` (m, +left, default 0): the line beside the route a controller that `avoids` drives on
  (`neupan`: its lane). The follower's off-path checks and progress count from it as from path
  shift's committed offset: never more than `path_shift.max_lead` ahead of the robot, so a
  controller passing an obstacle on its lane is not slowed as off path, and a lane that jumps
  (0 to 1 m, or across) neither slows the swerve onto it nor makes the progress skip a corner.
- `idle(seconds)` (default: nothing): the follower did not drive it for that long (a pause,
  REMOTE, a hold, another phase), told on the first tick it drives it again. `neupan` moves its
  clock on, so it solves anew instead of driving its plan from before the gap.
- `heading_error` (rad, +left, default None): the heading error its last command's yaw rate
  turns toward, set in `compute()` (`update()` clears it first). With it, a turn in place of
  its own (no translation, e.g. while the follower holds the robot) is raised to
  `turn.pivot_min_rate` ([turns in place](#pivot)); `holonomic` and `neupan` set it, None
  leaves its turns as they are.

The `avoidance_mode` of the follower is a plugin too: subclass `AvoidanceMode`
(`core/avoidance_modes/base.py`, with a `Config` dataclass if it has parameters) and register it
under `dharma.avoidance_modes`; the name is then a valid `avoidance_mode`, and its parameters
appear as `<name>.*` on the follower (`self.config` in the mode). The tracker calls every mode
through the same interface:

- `command(controller, request, avoidance) -> Command`: the command for this tick. The default
  is the controller's; `reactive` bends it by `navigation/avoidance`. `request` is the
  `TrackRequest` (route, progress, pose, speed, offset, `obstacles`: scan points in the robot
  frame), so a local planner can replace the controller here (or be a controller that
  `avoids`, above).
- `shifts(controller) -> bool`: True when obstacles are passed by path shift (`path_shift`
  with a strafing controller); default False.
- `reset()`: a new route or a restart.
- `needs_strafe` (class attribute): refused on a robot that cannot move sideways.
- `needs_avoidance` (class attribute, default True): the follower holds the robot while
  `navigation/avoidance` is missing or stale (`off`: False).

A mode is built per route with the robot profile (`Mode(robot)`); it has no parameters of
its own on the follower.

## Planner

1. `map` becomes a costmap at `costmap.resolution` (occupied and, with `unknown_is_obstacle`,
   unknown cells max-pooled). A cell closer to an obstacle than the **inscribed radius +
   `costmap.margin`** is lethal for every heading. Up to the **circumscribed radius + margin**
   the planner checks the **oriented footprint** at the heading the follower will use (along the
   path, the goal heading at the end); where it does not fit the cell is blocked and the search
   runs again (`search.footprint_retries`). Up to `costmap.inflation_radius` cells cost more
   near walls.
2. A\* (8-connected, no corner cutting). A robot inside the inflation walks out of it
   (`search.start_escape`); a goal inside an obstacle moves to the nearest cell within
   `search.goal_tolerance` where the robot fits at the goal heading.
3. Line-of-sight shortcuts (a line touching a cell corner counts both side cells, so it never
   slips through a diagonal pinch) that never get closer to a wall than the search, waypoints
   every `search.spacing`, smoothing when it stays clear.
4. `navigation/set_path`, then `navigation/start`. Arrival is tested against the goal the plan
   really ends at. `BLOCKED` for `monitor.replan_after_sec` or `OFF_PATH` plans again with the
   obstacles of the safety scan, up to `monitor.max_replans`; a stale safety scan, or one
   without data in every sector, is never read as clear (the goal fails). With only some
   sectors without data (a 270° scanner, one of two lidars silent) the replan goes on, but a
   path whose first stopping distance at full speed (`robot.limits`) would take the body,
   turns included, into a direction without data is refused (the goal fails), by the rule of
   the follower: a turn may swing the body up to `blind.turn_margin_m` into one. A replan waits
   up to `pose_wait_sec` for a fresh robot pose, as `go_to` does. Every failure after
   `set_path` stops the follower.
5. `planner/cancel` has its own callback group and is never blocked by a plan in progress; a
   cancel flag is checked between planning, `set_path` and `start`. `planner/plan` previews a
   plan without moving. The robot pose is used only when TF is younger than `tf_timeout_sec`;
   `go_to` and `plan` wait up to `pose_wait_sec` for one (TF may lag right after LOCALIZED)
   before refusing, on the services' thread (TF, status and cancel keep running); a parameter
   change rebuilds the costmap. Each input has a mutually exclusive callback group of its own
   and no QoS event handlers: on Jazzy either one makes the multi-threaded executor busy-wake
   and delays TF and services.
6. Between goals the planner holds no input it does not use: `perception/safety_scan` is
   subscribed when a goal begins and dropped 10 s after it ends (`utils.goal_inputs.IDLE_SEC`),
   the 10 Hz monitor runs only during a goal, and the TF listener goes 10 s after the last goal
   or plan when no plan runs. `planner/status` (`status_hz`) reads the robot pose only during a
   goal; `remaining` is the plan's length otherwise, as before. A plan builds the listener again
   and waits up to `pose_wait_sec` for the pose; a replan still needs a fresh safety scan.

## Follower

`navigation/set_path` (the planner) or the latched `navigation/waypoints` (the loader; a
redelivery with the same stamp is ignored) give it a route of at least two points. A running
follower starts over on a new route from where the robot is.

- **Start.** `navigation/start` keeps the progress when the robot is still near it, otherwise it
  locates the robot on the route (the leg it walks along wins over a parallel one). Beside the
  route it walks onto it first (`JOINING`, from up to `join.max_distance`); further away the
  start is refused. With `hooks.start` the robot moves only once every start hook succeeded
  (called asynchronously). Without a robot pose it waits up to `pose_wait_sec` for one (TF may
  lag right after LOCALIZED) before refusing; the control loop keeps running meanwhile.
- **Progress** is searched in a short window ahead, against the line the robot is meant to be on
  (route + path offset), and its advance per tick is capped: a parallel leg never captures it.
- **Speed profile**: curvature limit, approach speed at stop points and the end, backward pass
  `v[i] <= sqrt(v[i+1]² + 2 a_dec ds)`, the braking model of `dharma_utils.safety` (reaction time
  included) before every stop, forward pass `v[i+1] <= sqrt(v[i]² + 2 a_acc ds)`.
- **Path shift** (`avoidance_mode: path_shift`, omni robots, holonomic controller): slide
  sideways around obstacles of the 360° safety scan along a line parallel to the route, up to
  `path_shift.max_offset`, keeping its side, back to the route only after
  `path_shift.return_delay_sec`. Only offsets the robot reaches from where it is without sliding
  through an obstacle beside it count (the scan sees only the near side of a person). Points
  in route coordinates: a point whose nearest route point is a corner keeps its distance to
  that corner (beyond an outer corner the offset lines wrap around it), so a wall beyond a
  corner does not block the route before the corner. The
  speed limit uses the free distance at the target offset, the committed offset **and the
  measured lateral offset**, with the shared braking model. The **committed offset** (the one
  the robot executes and the off-path check compares with) moves at `path_shift.offset_rate`
  but never more than `path_shift.max_lead` ahead of the robot, so a held robot never leaves it
  behind. When the speed limit or the motion guard holds the forward motion (close to a person before the robot
  reached its offset), the robot still **slides sideways** toward the committed offset; the
  motion guard checks that slide on the 360° scan. While an obstacle ahead only limits the
  forward speed below the route's, it slides toward the offset at the slide speed (up to
  `path_shift.offset_rate`) and goes on along the route at the limited speed, never faster
  than the controller drives along its line (holonomic: `lookahead` m/s at most): the slide is
  no longer scaled down with the forward speed (it slid at a few cm/s toward a person ahead, so
  a legged robot seemed to stand in front of them, and then detoured). Near a stop point it
  stays on the route and waits for an obstacle instead of passing it.
- **Passing parallel** (path shift): something beside the body (a person, a bench, the wall of
  a corridor) only holds the robot when it touches the body: driving on parallel never comes
  closer, which the motion guard and the protective field allow too. With no offset that has
  its clearance, the robot keeps its own line as long as nothing is ahead on it (it used to
  wait until whatever stood beside it went away), and slides on once it can. It always may
  slide away from something beside it; when the guard holds a slide (someone right beside,
  toward the offset), it goes on parallel to the route.
- **Detours** (`detour.*`): when sliding does not get the robot on (stuck: slower than
  `detour.stuck_speed`, 0.1 m/s, on average for `detour.after_sec`, 1.5 s, and turned less than
  `detour.stuck_turn_deg`, while following and not near a stop point), it
  turns in place toward a gap and drives through it. Headings within `detour.max_angle_deg`
  (75°) of the route direction count when the body has room to turn onto them in place (360°
  scan, `safety.yaw_margin_deg`) and, turned, a clear straight run with the guard's margins
  (the static ones for [static obstacles](#static-obstacles)), as far as `detour.length` (2 m)
  and never further from the route than path shift goes (`path_shift.max_offset` or
  `search_offset`; with static obstacles in view under the static rule `static_max_offset`). The run
  that gets furthest along the route wins (at least `detour.min_progress`), a smaller turn
  breaks a tie. It drives at `detour.speed` (0.25 m/s), guarded; following goes on from there
  and path shift brings it back. The detour ends as soon as the way along the route is open
  again (someone stepped aside) or when the guard holds it for `detour.held_sec` (2 s). Status
  `detour: turning to +45 deg off the route, toward a gap`, then `detour: 1.2 m on at ...`.
  Sliding stays first: a slide is motion, not stuck. For a gap the robot passes only facing it
  (a diagonal opening narrower than the body is long, sides too close for the guard to let it
  slide, a robot that cannot strafe).
- **Backing up when stuck** (`backtrack.*`, on by default): no progress along the route
  (less than `backtrack.min_progress`, 0.3 m) for `backtrack.after_sec` (30 s) while following,
  held or not (an emergency, the guard, failed detours; pauses do not count), the robot backs
  up `backtrack.distance` (1 m) along the way it drove (the poses it followed through, around
  corners too; straight back along its heading without one) at `backtrack.speed` (0.15 m/s),
  keeping the heading it had there (a robot that cannot strafe drives it backward), then
  follows again from there: path shift and detours get the room the robot lacked where it
  stood (no slide, no turn). Reported `JOINING` with the message
  `stuck 30 s: backing up along the driven path 0.40 / 1.00 m (attempt 1/3)`. Reactive
  avoidance (its emergency cone looks ahead) is not applied; the motion guard checks the way
  back on the 360° safety scan (rear sectors, footprint) and the mux field too: a rear blocked
  for `backtrack.rear_hold_sec` (3 s), the timeout, or the robot moved away from the way
  (driven in REMOTE) ends it. After `backtrack.max_attempts` (3) at one place it stays `BLOCKED` and waits
  (`stuck: backed up 3 times, waiting for a clear way`); getting past that place counts the
  attempts anew.
- <a id="make-room"></a>**Making room before a turn** (`make_room.*`, off by default). A legged
  body may walk on while it turns in place (`robot.limits.turn_forward_left` /
  `turn_forward_right`, `turn_lateral_left` / `turn_lateral_right`, `turn_settle_time`): it
  turns about a centre beside it, and since the real creep is anything from none to the
  modelled one, every turn check takes the least room over centres sampled from `base_link` to
  the full one (`dharma_utils.safety.turn_room`). Such a body turns no slower than
  `MIN_TURN_RATE` (0.3 rad/s, the slowest measured): the guard and the mux refuse a turn that
  has no room at that rate, and check a cut turn again at the rate it is cut to (a slower turn
  creeps further per rad; `turn_rate`, the same in both; with `robot.limits.turn_creep_fast_rate`
  a turn is checked at its own rate instead, about its own circle with its ramp-up and braking
  creep). Detours and joins plan their turns at that rate with the room to stop from it
  (`turn_fits`). So close to something ahead the guard
  refuses the turn. When it refuses a turn in place the follower needs (onto the approach or
  joining yaw, onto the route after a stop point, at a corner, onto a detour heading: a detour
  run whose turn has no room yet is still planned, for this), the robot backs up straight,
  keeping its heading, by the shortest distance after which the modelled turn fits
  (`backup_for_turn`), plus `make_room.margin` (0.05 m: the yaw ramps up from rest while the
  body already creeps), along the driven trail when it ends at the robot. It backs at
  `make_room.speed` (0.15 m/s, never above `backtrack.speed` nor `known_free.unseen_speed`),
  forward command zeroed, and only into space known free: no obstacle within the braking sweep
  plus `safety.stop_margin` behind, no direction without data, no unseen space with the
  known-free rule; with that rule on but `safety_unseen` missing or stale it neither starts nor
  moves (`no room to turn: the known-free rule is inactive ...`). A turn refused because it
  swings into a direction without data is not made room for (backing up does not open it).
  With no room it does not start and says why once `BLOCKED`:
  `no room to turn -90 deg within 0.50 m back (0.10 m known free behind)`; while it backs it
  waits whenever the space behind stops being known free. It ends when the signed distance backed (forward coasting counts nothing)
  reaches the plan, after `make_room.timeout_sec` (8 s), or when the pose jumps (relocalized),
  never because the obstacle ahead is no longer seen (it may be in the self-filter band); then
  the turn is checked again. At most `make_room.attempts` (2) until the robot gets 0.5 m from
  where the last back-up ended on its own (or a backtrack ends), then it waits and backtrack
  takes over after `backtrack.after_sec`; a back-up that reached its distance gives the turn its
  own `after_sec`. A back-up along the trail rewinds it; a straight one drops the trail poses
  left ahead of the robot, so a later backtrack never drives back toward what it backed away
  from. Path shift (and a detour run) goes on from where the robot is; an approach keeps its
  position reached until the turn ends, then drives back onto the position. An `EMERGENCY` holds
  every motion unless `make_room.on_emergency` (off): then an emergency that comes within 0.5 s
  of a turn in place (the creep of that turn carrying something into the cone) backs up for it.
  Status (the phase stays):
  `making room to turn -90 deg: backing up 0.12 / 0.28 m (attempt 1/2)`, then
  `made room: backed up 0.28 m, turning (attempt 1/2)`. `make_room.max_distance` (0.5 m) bounds
  one back-up: a turn that needs more is left to backtrack.
- <a id="pre-turn"></a>**Backing up a little before a turn** (`make_room.pre_turn_distance`, 0:
  off). Legs swing beyond the modelled body while a legged robot turns: close to something it
  may touch it although the turn model lets the turn go. With `pre_turn_distance` > 0, a wanted
  turn in place of at least `make_room.pre_turn_min_deg` (30 deg; heading corrections never
  back up) that the guard lets go, with a seen obstacle within `make_room.pre_turn_near` (0.2 m)
  of the body or its parts, beside or ahead of it, first backs up `pre_turn_distance` (at most
  `max_distance`) when that gives the turn more room, then turns: the turn model (sweep, creep,
  drift, front gap) with the body grown by up to `pre_turn_near` (the legs) keeps more clearance
  after the back-up, or fits only after it. Otherwise it turns at once: nothing that near (open
  space); something a straight back-up brings no further from (beside the body: backing up moves
  it toward the front corners' sweep, and a creeping robot's turn would then be refused on the
  way); or a turn the model fits neither way (the guard refuses it on the way and making room
  above takes over). Seen obstacles only: unseen space (known-free rule) and directions without
  data are kept out of the turn by the guard already, and a back-up does not make the space
  beside the body seen. It is a back-up like the one above (same way back, speed, checks of the
  space behind, signed progress, timeout, pose jump, waiting, trail and approach handling) but
  not one of the `attempts`: once per place (until the robot gets 0.5 m from where the last
  back-up ended, or from where it found no room behind), never once the turn has started, and
  only with the whole distance known free behind; otherwise it turns at once. At a goal or stop
  already reached it backs up no further than keeps the position reached (twice
  `approach.position_tolerance` less 0.02 m, none below 0.02 m), so the goal is still reached
  without driving back. A back-up for a refused turn goes at least `pre_turn_distance` (one
  back-up, not two: none first right after any back-up). An `EMERGENCY` holds it, also one that
  holds only the forward motion (`path_shift.emergency_slide`). Status
  `making room to turn -90 deg: backing up 0.04 / 0.10 m first (legs: something within 0.30 m)`,
  then `made room: backed up 0.10 m, turning (before the turn)`. Needs `make_room.enabled`.
- <a id="make-room-switch"></a>**Switching making room** on and off: every `make_room.*` is a live
  parameter, read on the next control tick, so a robot that needs it sets it in its profile
  (`stack.yaml`, `/**/path_follower_node`) and an operator switches it off while Dharma runs
  with `ros2 param set /path_follower_node make_room.enabled false` (with the robot's
  namespace when it has one). Switched off during a back-up, the robot stops at once (zero
  command, no ramp), the back-up and its attempts are forgotten and the status says
  `making room: switched off (make_room.enabled false), stopped`; the turn is then guarded as
  without making room. `make_room.pre_turn_distance` 0 switches off only the back-up before a
  turn; one going on stops at once too, the attempts kept, status
  `making room: switched off (make_room.pre_turn_distance 0), stopped`. To keep the choice
  across restarts on one robot, put it in the robot's tuning file (`~/.dharma/tuning.yaml`,
  read by dharma_bringup at every start after the profile;
  [tuning file](../../system/dharma_bringup/README.md#tuning-file)):

  ```yaml
  /**/path_follower_node:
    ros__parameters:
      make_room.enabled: false
  ```

- <a id="retreat"></a>**Retreating from an emergency** (`retreat.*`, off by default). An
  `EMERGENCY` (something in the emergency cone of `obstacle_avoidance_node`) holds every motion of
  a robot that does not slide on one (`path_shift.emergency_slide` false, or not following with
  path shift): a turn in place of a body that creeps forward (`robot.limits.turn_forward_*`) would
  walk it into what is there. With `retreat.enabled`, an emergency **seen** for `retreat.after_sec`
  (1 s; the release hold of `safety.emergency_release_sec` does not count, so someone passing makes
  no motion; a gap of 0.3 s or less in the avoidance flag does not start the wait over, a longer
  one or a pause does) backs the robot `retreat.distance` (0.3 m) away from it, **translating
  only**: `wz` is exactly 0 all the way. The direction is straight back or up to
  `retreat.max_angle_deg` (60 deg, at most 75: diagonally back) to either side, away from the seen
  obstacle ahead nearest the body: more than 0.1 m right of the centre line (front-right) it takes
  the diagonal `max_angle_deg` to the left (rear-left), or without room there the direction with
  room closest to it; dead ahead (or nothing seen ahead any more) straight back, or without room
  there the closest diagonal with more room; never one that moves toward the obstacle. A robot
  without `vy` backs straight only. **With no way back** (someone right behind) and
  `retreat.escape_max_deg` set (0, the default: off; else at least `max_angle_deg`, at most 150;
  with `vy` only) it **escapes** instead: beyond `max_angle_deg` up to `escape_max_deg` from
  straight back to either side, sideways (90 deg) before diagonally forward (the least forward
  first), among equals on the side away from the obstacle, then the one with more room; never one
  with any part toward the obstacle (with that point on the centre line, or nothing seen ahead any
  more, nothing at 90 deg or beyond), and with every check below, as a way back. Only when the
  search within `max_angle_deg` finds nothing: with room back it backs away exactly as without the
  escape. **Only with the known-free rule** (`known_free.enabled` and a fresh
  `perception/safety_unseen`): with the rule off or inactive it neither starts nor moves
  (`no retreat: the known-free rule is off ...` / `... is inactive ...`), since otherwise nothing
  would keep it out of space nobody has observed. Only into space known free for the whole
  distance, as [making room](#make-room): the swept body and its parts (`robot.body.boxes`) keep
  `safety.stop_margin` plus the stopping distance to seen obstacles, enter no direction without
  data and no unseen space, and the guard (pass margins, a person walking in) lets it go at
  0.05 m/s or faster to its end. Speed `retreat.speed` (0.15 m/s, never above `backtrack.speed` nor
  `known_free.unseen_speed`), ramped along the direction (no axis faster than
  `robot.limits.max_accel`). It keeps to its line: it steers toward the line 0.05 m ahead and
  against measured motion beside it (`safety.check_measured`'s twist beyond
  `safety.measured_deadband`: a body that creeps forward while it slides), always within
  `max_angle_deg` (an escape: its own angle) of straight back in the robot frame, so never more
  toward the front than planned; the guard's cuts scale both axes together and it stops with zero
  at once, so no ramp per axis bends it toward sideways. Checked every tick: with the room gone
  (someone steps in behind) it holds with zero until the room is back. It ends on the signed
  distance along its line (forward coasting counts against it), `retreat.timeout_sec` (6 s), a pose
  jump, 0.1 m off its line, 0.02 m forward of where it started (an escape diagonally forward: of
  its line), its line (a yaw) or the motion so far (creep it cannot hold) more than 10 deg beyond
  `max_angle_deg` (an escape: its own angle) from straight back, an interruption (a pause, a stale
  input) or being switched off, **never because the obstacle is no longer seen**; then the route,
  making room, detours and backtrack go on as before, the emergency must be seen `after_sec` again
  for another one. After a diagonal retreat or an escape the backtrack trail starts over (backtrack
  backs straight back from there, not across the diagonal toward the obstacle's side). At most
  `retreat.attempts` (2) until the route progress gets 0.5 m past where the first one started; a
  new route or lap that passes within 1 m of that place (a replan while blocked) keeps the count.
  Then no more retreats there, but **backtrack still acts**: still stuck after
  `backtrack.after_sec` it backs up `backtrack.distance` straight along the driven path, up to
  `backtrack.max_attempts` times (someone following the robot pushes it back at most `attempts` x
  `distance` plus `backtrack.max_attempts` x `backtrack.distance`; `backtrack.enabled` false for a
  real hold). Never while another back-up goes on: `make_room.on_emergency` (the creep of a turn
  just made, at once) goes first. The control mux needs no change: its field checks a translation
  along its own sweep, so what is ahead never stops a retreat and something appearing behind
  (beside, for an escape) does. Status
  `EMERGENCY: obstacle in the emergency cone | retreat in 0.4 s` (only while one can follow), then
  `EMERGENCY: retreating 0.12 / 0.30 m rear-left 60 deg (attempt 1/2)`,
  `EMERGENCY: retreated 0.30 m rear-left 60 deg (attempt 1/2)`; an escape
  `EMERGENCY: retreat: sliding sideways left 0.12 / 0.30 m (attempt 1/2)`,
  `... retreat: slid diagonally forward right 0.30 m, 105 deg off straight back ...`; holding
  `... | no retreat: nothing known free 0.30 m behind` (with the escape on: `behind or aside`),
  `... | no retreat: no way back 0.30 m the guard lets go (its margins)` (`no way back or aside`),
  `... | retreated 2 times here, no more retreats`,
  `... | waiting: the space rear-left 60 deg is not known free`; ended early
  `EMERGENCY: retreat: it moved 75 deg off straight back (creep), stopped (attempt 1/2)`.
  **Switching it off**: every `retreat.*` is live;
  `ros2 param set /path_follower_node retreat.enabled false` (with the robot's namespace when it
  has one) stops a retreat going on at once (zero command, status
  `EMERGENCY: retreat switched off (retreat.enabled false), stopped`, its attempts forgotten) and
  an emergency holds every motion again. To keep that across restarts put `retreat.enabled: false`
  under `/**/path_follower_node` in `~/.dharma/tuning.yaml`, as for
  [making room](#make-room-switch).
- **Lanes** (path shift): bounded ahead on both sides (a narrow corridor, between a person and
  a wall), with less than `path_shift.centre_room` (0.25 m) beside the body, the robot drives
  in the middle of the lane, to the centimetre (the 10 cm offset steps and the switch margin
  missed a corridor 0.80 m wide whose middle was 5 cm off the route). Under the
  [static rule](#static-obstacles) a static wall keeps `path_shift.static_clearance` instead of
  `clearance` (a person keeps `clearance`; between the two the middle is the middle of what each
  keeps), and the room beside the body compared with `centre_room` is the room to the walls.
  With no clear offset (a lane that looks too narrow: 1 deg sector points 3 m ahead lie up to
  5 cm inside a wall), the lane's middle is one of the lines compared for the most room ahead,
  so the robot heads for the middle of a tight corridor slightly off the route and centres in it.
- **Patience** (path shift): held for `path_shift.patience_sec` (3 s) with no clear offset (a
  person or a box wider than `max_offset` allows), path shift **searches** the offsets up to
  `path_shift.search_offset` (1.5 m) with the same rules (status message `offset ... searching`).
  The search ends once a clear offset within `max_offset` is the target again and the committed
  offset is back within it. With no clear offset there either, the robot waits as before
  (BLOCKED after `safety.blocked_timeout_sec`). `search_offset <= max_offset` turns it off.
- <a id="static-obstacles"></a>**Static obstacles** (`safety.static_enabled`, default off:
  nothing changes). The follower then subscribes `perception/safety_moving` (dharma_perception:
  a `SectorScan` with every `perception/safety_scan`, the same header and sectors, each range the
  nearest obstacle in that sector **not** known static, `BLOCKED` copied). A sector whose safety
  scan range is nearer than its moving range has a static obstacle at the scan range (and the
  moving one, if any, behind it); every other sector is as before. Missing, stale (not in within
  0.1 s of its safety scan: the last pair is used that long, then the scan alone) or not
  matching (another stamp, frame or sector layout) the whole scan counts as moving, exactly as
  without the rule, with a warning every 10 s. Moving obstacles keep every rule above unchanged.
  Static ones (a wall, a shelf, a box; or someone standing still, hence the speed cap):

  - the **motion guard** checks them with `safety.static_lateral_margin` (0.06 m) and
    `safety.static_pass_margin` (0.07 m), at most `lateral_margin` and `pass_margin`, and **no
    person allowance** (`v_h = 0`: the plain braking model); `safety.stop_margin` stays. A static
    obstacle within `safety.static_slow_distance` (0.5 m, 0: off) of the body or its parts caps
    the translation at `safety.static_slow_speed` (0.3 m/s). Turns keep today's room to every
    obstacle; the measured motion (`safety.check_measured`) is checked with the same split;
  - **path shift** keeps `path_shift.static_clearance` (0.06 m, at least
    `static_lateral_margin`) beside the body to them, in its offset choice and in
    [lanes](#follower): a corridor between static walls is driven in its middle as soon as that
    clearance fits;
  - **far sideways** (`path_shift.static_max_offset`, 0: off): when no offset up to
    `max_offset` (`search_offset` while searching) is clear, but one would be without the static
    obstacles (they alone block the lane; people across it still make the robot wait), path
    shift takes the offsets up to `static_max_offset` at once, without the patience wait
    (status `offset -1.00 m past static`). It keeps its side while the obstacle is beside the
    body (no way back through it), returns only once past it (after `return_delay_sec`, at
    `offset_rate`), so it rejoins the route further along, never at the blocked point; the wide
    offsets close once a clear target and the committed offset are back within `max_offset`. A
    detour may then end as far from the route; one that ends beyond `search_offset` keeps the
    wide offsets open;
  - the follower never pushes back onto the route meanwhile: the off-path check compares with
    the committed offset, and the front and rear checks (guard, known-free rule, mux) stay.

  On the S10 (footprint 0.84 x 0.46 m with the wheels, 1 deg safety sectors, the values of
  `dharma_robots` s10/stack.yaml with `static_lateral_margin` = `static_clearance` 0.06 m) the
  unit-test rig drives a straight static corridor down to **0.61 m** wide (0.075 m each side of
  the body, 0.3 m/s) with its middle from 4 cm right to 5 cm left of the route, 0.60 m only with
  the route in its middle, 0.59 m is refused; without the rule (`lateral_margin`, `clearance`
  0.08) the narrowest is 0.66 m (0.64 m refused: the sector points pull a wall toward the body,
  into the 0.08 m band). The mux's static field (`field.static_*`, dharma_control) must let the
  robot as close, and every static margin (here, there and `path_shift.static_clearance`) must
  stay 0.01 m beyond the LiDAR's side self-filter band (`filter.self_margin_side`, 0.05 m on the
  S10): a wall inside it is filtered out as the robot itself.

- **Emergency while path shifting** (`path_shift.emergency_slide`, default on): an obstacle in
  the emergency cone of `obstacle_avoidance_node` holds a following, path-shifting robot only
  forward: `vx` drops to 0 at once (no ramp) and stays 0 for `safety.emergency_release_sec`
  after the cone clears, while the robot may still slide sideways toward its offset (and turn),
  checked by the motion guard. A pole in the cone with room beside no longer holds it for good;
  the status message starts `EMERGENCY: ..., forward held`. Off: every command is zero.
  `path_shift.emergency_slide_speed` (0: any) caps that slide; with the known-free rule a slide
  into space not known free is held too.
- **Facing the way round** (`holonomic.heading_follows_motion`, 0 by default): path shift slides
  the robot past an obstacle with its heading along the route (it crabs). Above 0 the heading
  turns that share of the way toward the motion (toward the carrot on the shifted route), as a
  person walks round something, and back once the offset holds; a motion more than 90° off the
  route keeps the route heading. `holonomic.heading_follows_unseen` is the share while the way
  to the carrot leaves known-free space (known-free rule): a robot with LiDARs only at the
  front and the rear turns its sensors toward where it goes instead of crabbing into the slab
  beside it it does not see. The turn is guarded like any other (`robot.limits.turn_drift`,
  `robot.limits.turn_front_clearance`, the known-free turn margin): without room to turn the
  robot slides as before, or waits.
- <a id="known-free"></a>**Known-free rule** (`known_free.enabled`, default off: nothing
  changes). The follower subscribes `perception/safety_unseen` (where space stops being known
  free per sector of the safety scan, see dharma_control's
  [known-free rule](../dharma_control/README.md#known-free)) and limits every guarded command
  with the mux's function: speed toward unseen space capped (`known_free.unseen_speed`, ISO
  3691-4 4.8.2.1 e) i)), turns slowed so the swept body enters unseen space by at most
  `known_free.turn_margin`. Path shift never slides into space not known free: a slide whose
  stop (with the person allowance) would reach it is held (the robot goes on along the route,
  waits, or turns toward it first with `holonomic.heading_follows_unseen`). Missing or older
  than the safety scan by more than `known_free.max_age_sec`, the rule is inactive: a warning
  every 5 s and `path_follower: known-free rule` at WARN on `diagnostics` (never ERROR; see
  dharma_control for the `health/status` entry). Use the same `known_free.*` values as the mux
  (`known_free.turn_drift_rate` too). The controller's own strafe toward path shift's offset
  (or back to the route) is gated like a slide: its part across the route is dropped while it
  would not stop short of unseen space; on the route, tracking corrections pass.
- **Measured motion** (`safety.check_measured`, default off): the guard also checks the motion
  the robot makes (odometry): a legged robot creeps forward while it slides, drifts while it
  turns and coasts after a stop. Only the excess counts: the measured translation the command
  does not ask for (outside its direction, beyond its speed, all of it while standing), and
  only above `safety.measured_deadband` (0.05 m/s), so a legged body's sway beside a wall never
  stops a clear parallel motion. While that excess cannot stop short of an obstacle (or, with
  the known-free rule, of unseen space), the command's translation is cut to a standstill (its
  turn stays guarded) unless it moves away from the excess. Held slides and parallel moves
  are checked the same way.
- **Cruise is the top speed.** No command of the follower is faster than `speed.cruise` (and
  the robot's limits), whatever asks for more (a controller, a route); a live change of
  `speed.cruise` moves that cap too.
- **Reactive** (`avoidance_mode: reactive`): `navigation/avoidance` bends the command. A
  strafing controller (holonomic) drives exactly the heading the policy chose (`heading_offset`
  from the direction of travel, robot frame, at the controller's speed), so the pull back
  toward the route cannot bend a clear course into the obstacle; a steering controller turns
  its direction of travel by it. `yaw_rate_bias` (rad/s) is added to the yaw rate. When the
  policy lets go beside an obstacle and the guard holds the pull back toward the route, a
  strafing robot goes on parallel to the route until the way back is clear. See
  [Reactive avoidance](#reactive-avoidance).
- **Stop points** are detected by progress (the stop is within `approach.radius` along the
  route) and by distance minus the path offset; one is skipped only once the progress passed it
  by `approach.skip_margin`. At a stop: final x / y / yaw approach, `ARRIVED`, `hooks.inspection`
  (asynchronous; answers for an earlier stop or route are dropped), dwell, `DEPARTED`. Reactive
  avoidance does not hold a dwelling robot (it stands; the guard still applies).
- **Back up after the inspection** (`inspection.reverse_distance_m > 0`, default 0 = off): after
  `DEPARTED` the robot reverses straight along its heading at `inspection.reverse_speed`
  (reported `JOINING`, message `backing up from stop N`). The motion guard checks it on the
  360° safety scan (rear sectors, footprint) and the back-up ends early once the rear is blocked;
  reactive avoidance (its emergency cone looks ahead, at the inspected object) is not applied.
  Then the robot walks onto the route (`JOINING`) at the first route point, from
  `reverse_distance_m` past the stop on (within `join.max_distance`), whose straight approach is
  clear from where it stands: the footprint swept along the way (the guard's model) reaches the
  point with the room the guard still needs there. An omni robot more than 20° off the route
  heading turns in place onto it first (`turning onto the route at point M`), then walks
  straight to the point. With no clear way it stands and reports `BLOCKED` at once with the
  reason (`after backing up from stop N the way to waypoint M is blocked`) and plans again every
  tick: a goal from `planner/go_to` is replanned by the planner, any other route goes on once a
  way clears.
- **Motion guard**: every command (following, joining, backing up, final approach) is limited
  along its direction by the 360° safety scan with the footprint and the braking model; turning
  too. It uses the point model of the control mux field (`dharma_utils.safety`, the same code in
  dharma_control): the sector centres; the footprint at its own orientation swept along the
  commanded translation, widened across it by `safety.lateral_margin` once (no bounding box
  rotated to the motion, so a diagonal course passes where the body passes); a point already
  beside the body within the margin may be passed but not approached. A point the body would
  hit is stopped `safety.stop_margin` short, a point it passes within `lateral_margin`
  `safety.pass_margin` short (the field's `margin`): the guard refuses no pass the field
  allows. The stopping distance includes a person walking toward the robot at
  `safety.human_speed` (see [Speed and separation](#speed-and-separation)). `lateral_margin`,
  `human_speed` and `pass_margin` default to the mux field's values and must not be below them,
  so the follower never plans a motion the mux refuses; the follower asks `control_node`
  (`control_mux_node`) for its field parameters once and logs an error when the guard is less
  cautious. It also asks for the mux's `blind.turn_margin_m` and logs an error when its own is
  wider, since the mux would then stop turns the follower plans (a mux without that parameter
  is not checked for it).
- **Sectors without data** (blocked: NaN, 0 or less, -inf; or a scan that does not cover the full
  circle) count as obstacles from the body edge outward in their direction (for the guard, detours,
  backing up and path shift; path shift leaves them out only near a corner, see below), so in AUTO only the motion toward them stops: a robot whose
  rear is not seen drives forward and refuses to back up.
  They do not limit the speed or the turn on their own: only the braking arc of the whole command
  (driving and turning together) counts, and a command whose arc would take the body into one stops
  as a whole, since a slower one would still creep into it. The side of the body that leads the
  translation (the rear when reversing, the left side when moving left) never enters such a
  direction; elsewhere a turn may swing the body, its corners above all, up to
  `blind.turn_margin_m` (0.10 m, per robot) into it. So with a blind rear a robot drives forward,
  turns in place and keeps the turn of a forward arc, but refuses to back up, even by less than the
  margin and at any speed: when the braking distance is shorter than the gap between the body and
  the unseen points plus one step (8 cm), the translation is also checked straight over those 8 cm.
  A refused turn stalls the follower like a refused translation, so it goes `BLOCKED` and replans
  instead of holding. While the scan has such sectors, an omni robot's final approach and its walk
  onto the route keep the heading until the robot is in position and turn in place there: turning
  while it moves can take the side that leads into one (a goal that faces across the last leg, with
  a blind rear), which the guard refuses. A holonomic follower on an omni robot also turns only in
  place at every corner of the route (owner decision 2026-12-07, option b): within the controller's
  lookahead of a corner (the route turning more than 10° from the heading) it drives on with the
  heading it has to where its heading line meets the next leg, turns in place onto that leg, and
  drives on without strafing until it is that lookahead past the corner, so the front leads every
  move and the control mux lets the route finish. That drive is no faster than the translation the
  follower would command there, so reactive avoidance that stops the robot stops it too. Path
  shift stays on the route meanwhile, and there it takes only the seen sectors for obstacles: the
  unseen points move with the robot and made it shift, or stop it, beside the route for nothing;
  the guard still keeps the body out of them. Away from corners path shift counts them, so it
  commits to no offset the guard would refuse. No detour starts within that lookahead of a corner,
  before or past it (along the whole of a curve tighter than about 4 m radius): the robot waits for
  an obstacle there until it goes `BLOCKED` and replans.
  With `blind.turn_margin_m: 0.0` no turn may swing the body into it, and a rectangular robot does
  not turn in place there. With no sector with data the scan is blind.
- <a id="pivot"></a>**Turns in place fast enough to stay in place** (`turn.*`, off by default).
  A legged body walks on while it turns in place, at about the same speed whatever the yaw rate
  (the Lynx S10 0.05-0.1 m/s), so a slow turn walks a circle: about 0.4 m radius at 0.3 rad/s,
  0.2 m at 0.56, 0.08 m at 1.0. With `turn.pivot_min_rate` above 0 every turn in place the
  follower commands (`|vx|` and `|vy|` up to 0.02 m/s: onto the approach or joining yaw, onto
  the route after a stop point, at a corner, onto a detour heading, and the holonomic or NeuPAN
  controller's own heading turn while the follower holds the translation) goes at least that
  fast, at most `robot.limits.max_wz` (so above `approach.max_yaw_rate` and
  `detour.max_yaw_rate` when set higher), until a stopping profile takes over: no faster than
  `sqrt(2 a (|error| - turn.coast))`, `a` the robot's `max_yaw_accel` (also the command
  shaper's slew limit, which then brakes it along the profile), so the turn has braked to 0
  `turn.coast` (0.12 rad, the 7° the S10 turns on after a zero command on average) before the
  heading and the robot coasts the rest. It only ever raises the rate the phase asks for: near
  the heading, where the profile is below that rate, the phase's own law goes on as before and
  stops within its tolerance (`approach.yaw_tolerance_deg`, 3° for a detour), so a robot that
  coasted less than `turn.coast` still gets there. Not raised: a turn while driving (heading corrections, an omni approach moving and turning
  together), within 3° of its heading or away from it, the turn of a controller that reports no
  heading error (`PathController.heading_error` None: the steering controllers). The faster turn
  is what the motion guard, the known-free rule (`known_free.turn_drift_rate`) and the mux field
  check, and they may slow or stop it as any other; recomputed every tick from the heading
  error, a cut turn goes on at the cut rate (no fight), a refused one is refused as before
  (making room, `BLOCKED`). From rest the shaper ramps it up at `max_yaw_accel`: 0.375 s to
  0.6 rad/s at 1.6 rad/s². AUTO only: the mux raises a REMOTE turn itself
  (`field.pivot_min_rate`, dharma_control).
- **Command shaper**: robot envelope (x and y scaled together, `vy = 0` for diff robots),
  smoothing of yaw rate and sideways speed (a smoothed sideways speed below 1 mm/s is 0 when the
  target has none), slew limits from `robot.limits`, non-finite -> 0.

| State          | Meaning                                                                                            |
| -------------- | -------------------------------------------------------------------------------------------------- |
| `INACTIVE`     | not running; one zero command on entering it                                                       |
| `JOINING`      | walking onto the route (also backing up after a stop point or, stuck, along the driven path)       |
| `FOLLOWING`    | following                                                                                          |
| `APPROACHING`  | final x, y, yaw approach to a stop point or the goal                                               |
| `DWELLING`     | at a stop point (dwell and inspections; the timer is frozen while paused)                          |
| `PAUSED`       | `pause_reasons` hold: zero every tick                                                              |
| `BLOCKED`      | standing still (measured) for `safety.blocked_timeout_sec` while meant to move; the reason         |
| `OFF_PATH`     | further than `safety.off_path_stop` from the route (beyond the path offset): stopped, start again  |
| `GOAL_REACHED` | at the end of the route, within the approach tolerances                                            |
| `FAILED`       | the final approach timed out off the goal (`approach.timeout_sec`); the message gives the distance |

**BLOCKED** comes from the measured pose, not from the command: the robot moved less than
`safety.stall_distance` and turned less than `safety.stall_yaw_deg` for
`safety.blocked_timeout_sec` while it was meant to move (not while dwelling or paused). A robot
held by the control mux (field STOP, not armed) is therefore BLOCKED too and the planner
replans.

**Pause reasons**: `operator` (`navigation/pause`, cleared by `navigation/resume` or start),
`estop` (from `control/status`, **sticky**: cleared only by `navigation/resume` once released),
`remote` (while the mux is in REMOTE), `disarmed` (while `control/status` reports navigation
not armed in AUTO: the follower sends neutral commands, which arm it in the mux; so a follower
started before, right after or across a respawn of the mux moves), `localization` (while
`localization/status` is NONE, cleared when localized again), `battery` (below
`critical_battery`). Below `low_battery` a loop route finishes its lap and stops. The
`battery` percentage is multiplied by `battery_scale` (1; 0.01 for a driver that reports
0..100). A result outside 0..1 is unknown (the levels stay as they were) and is warned about
once, with the topic; NaN (not measured) is unknown without a warning.

**Holds with a zero command every tick** (status message prefix): `TF_STARTING` (no pose yet),
`TF_STALE` (older than `safety.tf_timeout_sec`; between `safety.tf_compensate_sec` and the
timeout the pose is predicted forward with the odometry twist), `TF_CLOCK` (a pose from the
future), `SCAN_STALE`, `SCAN_BLIND` (no sector has data, or the scan is not in `robot.frames.base`), `AVOIDANCE_STALE`, `EMERGENCY` (held for
`safety.emergency_release_sec`; a following, path-shifting robot is only held forward, see
`path_shift.emergency_slide`; with `make_room.on_emergency` one that comes just after a turn
in place backs up for it, see [making room](#make-room); with `retreat.enabled` one seen for
`retreat.after_sec` backs away from it, see [retreating](#retreat)). Stop, shutdown and a failing control tick publish zero.

All state-changing callbacks and the control loop share a lock (the callbacks one mutually
exclusive callback group, the loop another); service calls to hooks are asynchronous. The safety
scan, `perception/safety_moving`, `perception/safety_unseen`, `navigation/avoidance` and `odom`
have a third group and a small lock of their own, so they run beside the control loop: the
executor serves a due timer before every subscription of its group, and a loop that overruns
its period on a loaded core would keep them waiting. The follower spins three threads. The
inputs of the follower, the docking node
and the avoidance node have no QoS event handlers (the default of `DharmaNode`): on Jazzy
they make the multi-threaded executor busy-wake and delay TF, timers and services. The follower
and the planner read `perception/safety_scan`, and the avoidance node `perception/sector_scan`,
best effort with a queue of one (`SENSOR_LATEST`): a callback that falls behind takes the newest
scan next. The avoidance node runs on rclpy's events executor where rclpy has one (Jazzy; see
dharma_utils, `DHARMA_EVENTS_EXECUTOR=0` turns it off).

An idle follower (no run, not even a paused one, and no `hooks.start`) drops its TF listener
(`/tf`, `/tf_static`) and its `odom` subscription once it has not wanted the robot pose for 10 s
(`utils.pose_source.TF_IDLE_SEC`). A route change subscribes `odom` again and a start both, and
the start waits up to `pose_wait_sec` for the first pose as before. The control loop looks the
pose up only during a run. The scan, avoidance, status, battery and route inputs always stay.
The follower and the planner spin on dharma_utils' `compat.MultiThreadedExecutor` (`run()`): a
message of a dropped input that the executor had already found is skipped, where rclpy on Foxy
and Humble raises `InvalidHandle` and the node exits.

`navigation/status` (latched) goes out every control tick during a run (moving, paused or
blocked), every tick for 1 s (`utils.outputs.STATUS_HOLD_SEC`) after its content changed or a
route, start, stop, pause or resume request came, and else once a second unchanged
(`HEARTBEAT_SEC`).
`navigation/controller` (latched JSON, on a change, at most every 0.2 s) carries the
controllers offered, the active one, its `status` and `path_shift`:
`{"active": true, "offset": -0.45, "target": -0.6, "limit": 0.8}`. `active`: path shift passes
obstacles on the loaded route (`avoidance_mode: path_shift` with a strafing controller that does
not avoid itself; false without a route and under `neupan` with `own_avoidance`); `offset`: the
committed offset (m, +left, 0 between runs), `target`: the offset it moves to, `limit`:
`path_shift.max_offset` (`search_offset` while searching). The bridge puts it in its state.
`navigation/markers`, a drawing per tick, is built only while something subscribes (RViz), and
so is the avoidance node's `navigation/avoidance_markers`; `navigation/route_markers` is latched
and changes with the route or the next stop point.

## Reactive avoidance

`obstacle_avoidance_node` runs one policy (`policy`: `vfh`, `follow_gap`, `potential_field`,
`braitenberg`, or a plugin) on every `perception/sector_scan`.

- **Direction of travel.** Only the sectors within `shared.window_deg / 2` (default ±90°) of the
  direction of travel are evaluated, with angles relative to it; the emergency cone is centred
  on it. The direction is forward, or backward while navigation reverses
  (`control/nav_cmd_vel` with `vx < 0`), which needs a 360° scan. Obstacles behind never steer
  the robot. Blocked or NaN sectors (0 or less, -inf too) are obstacles at the robot; a sector
  at +inf has nothing in range and counts as `range_max`. No sector around the direction of
  travel is an emergency.
- **Body width.** `vfh` and `follow_gap` choose a heading that is a collision-free straight
  course: an obstacle sector at range `d` blocks every heading within
  `asin((w + shared.body_margin) / d)` of it, where `w` is the half width of the swept path
  (`robot.footprint.half_width` for a robot that turns onto the heading; an omni robot keeps its
  yaw and sweeps the projection of its footprint across a diagonal heading). A heading beyond
  `shared.max_heading_offset_deg` is no way out: the robot slows to a stop instead of steering
  into a clipped collision course. `potential_field` and `braitenberg` choose no heading (they
  push away from danger) and are only windowed.
- **Defaults against the guard.** `shared.safe_distance` (1.5 m from `base_link`) must reach
  beyond where the follower guard stops for an obstacle ahead: the front edge plus
  `safety.stop_margin` plus the protective distance at cruise speed, about 1.4 m with the
  default profile. With 1.0 m the policy saw a person on the route only once the guard had
  stopped the robot, and from a standstill no heading within `max_heading_offset_deg` was
  clear. `shared.body_margin` (0.15 m) stays above the guard's `safety.lateral_margin`
  (0.10 m) plus the quantization of the safety scan (half a 5° sector is about 0.04 m at
  1 m), so a chosen heading is not held.
- **Emergency reach.** The emergency stop fires for an obstacle in the cone within the leading
  footprint edge plus `shared.emergency_distance` (0.75 m from `base_link` for the default
  body). `shared.safe_distance` must pass that reach for the longer of the front and the rear:
  the node refuses to start, and refuses `ros2 param set`, otherwise. The RViz cone on
  `navigation/avoidance_markers` shows the reach in the direction of travel.
- **Limit (VFH between walls).** A heading is blocked as an infinite straight course: every
  obstacle sector within `safe_distance` blocks the headings within
  `asin((w + body_margin) / d)` of it. In a corridor whose walls are within `safe_distance` of
  the robot (E4: 3 m wide, walls 1.5 m from the route) the walls block the diagonal headings
  toward the gap beside a person near the middle of the route, and the person blocks the rest:
  no run of `min_gap_width_deg` is free, the policy slows to a stop and the follower reports
  `BLOCKED` (the planner replans a `planner/go_to` goal). The gap beside the person is wide
  enough for the body; path shift (`avoidance_mode: path_shift`, holonomic robots) passes it.

**360° configuration** (avoidance around the robot, also while backing up after an inspection):

```yaml
/**/lidar_sector_node:
  ros__parameters:
    front.fov_deg: 360.0 # perception/sector_scan over the full circle
    front.num_sectors: 72 # 5 deg sectors
/**/obstacle_avoidance_node:
  ros__parameters:
    shared.window_deg: 180.0 # evaluate +-90 deg around the direction of travel
```

## Speed and separation

The follower guard and the control mux field add the separation term of ISO/TS 15066 speed
and separation monitoring: the protective distance of a motion is
`v t_r + v² / 2a + v_h (t_r + v / a)`, the robot's stopping distance plus the distance a person
walking toward it at `v_h` covers until it stands. `safety.human_speed` (follower) and
`field.human_speed` (mux) default to **0.5 m/s**. The static model (`v_h = 0`) let a person
walking at 0.2 m/s brush the robot in the evaluation (E4 `beside_route` seed 15, clearance
−0.005 m); 0.5 m/s covers a slowly walking person with a margin while keeping the robot able to
pass people in corridors and reach stop points near objects. ISO 13855 assumes 1.6 m/s for a
walking person approaching a machine: use that where people may hurry toward the robot (the
robot then keeps about `1.6 t_r` ≈ 0.4 m more distance and slows much earlier).

## Docking

`docking_node` docks onto a charger marked by a fiducial tag and starts charging. The dock tag
is the tag that the active site declares with the role `dock` in its `tags.json`; the node
takes it from `site/tags` (latched, `SiteTags` from the site manager). `docking/dock` is
refused, with a message that names the site, until `site/tags` has arrived, when no site is
loaded, and when the site declares no dock tag or more than one. The frame is captured when
`docking/dock` is accepted: a site switch during an attempt does not change it. The detector
(apriltag_ros, dharma_perception's ArUco detector, ...) puts the tag on TF under the camera;
the node looks up `odom -> tag` through the camera, so it works with any mounting and detector. Its commands go to `control/dock_cmd_vel`,
its own source of the control mux (the mux's protective field applies); `docking/dock` stops
the follower first (`hooks.navigation_stop`), and the mux lets docking drive once the follower
has been silent for `nav_timeout_sec`.

```
SEARCHING ─► CENTERING ◄─► APPROACHING ─► SETTLING ─► ENGAGING ─► CHARGING ─► DOCKED
    └─── failed attempt: BACKING_OFF ─► SEARCHING (retry.max_retries), then FAILED
UNDOCKING: hooks.stop_charge ─► hooks.release ─► back away undock.distance ─► IDLE
(a step whose hook group is empty is skipped: no hooks and no confirmation, SETTLING ─► DOCKED)
```

- **Tag geometry.** The tag's `normal_axis` (z for apriltag_ros and ArUco) gives the plate
  normal; its sign is the one pointing at the robot, so the detector's convention does not
  matter. The docked pose is `goal.distance` along the normal (plus `goal.lateral_offset`,
  `goal.yaw_offset_deg`), facing the tag (`goal.direction: forward`) or away from it (`backward`,
  a rear camera). Detections are folded into a dock estimate in `robot.frames.odom` (weight
  `tag.smoothing`, jumps beyond `tag.max_jump` rejected, `tag.max_outliers` in a row restart it),
  so short dropouts do not stop the robot.
- **Centring.** Omni / legged robots slide and turn onto the approach line until within
  `centering.lateral_tolerance` and `centering.yaw_tolerance_deg` for `centering.hold_sec`; diff
  robots turn toward the line `approach.look_ahead` ahead and correct the offset by steering.
- **Approach** at `approach.speed` (`kp_distance` near the goal, floor `min_speed`), corrected
  sideways (`kp_lateral`, `max_lateral_speed`) and in heading (`kp_yaw`, `max_yaw_rate`), capped
  by `robot.limits`. Beyond `centering.realign_lateral` / `realign_yaw_deg` it stops and centres
  again. Within `approach.blind_distance` the estimate freezes and the tag may leave the view.
- **Settle** `settle.time_sec`, then the pose is checked against a fresh detection (or the
  estimate): `settle.distance_tolerance`, `lateral_tolerance`, `yaw_tolerance_deg`.
- **Retries.** A failed attempt (tag not in view for `supervision.search_timeout_sec`, lost for
  `lost_timeout_sec`, a centring or approach timeout, the settle check, no odometry pose, or a
  robot commanded but not moving for `stall_timeout_sec`) backs off `retry.backoff_distance` and
  starts over, `retry.max_retries` times, then `FAILED`.
- **Hooks** (`std_srvs/Trigger`, every service of a group in parallel, `hooks.timeout_sec`):
  `engage`, after `engage_settle_sec` `start_charge`, then, when `charge.confirm_timeout_sec`
  is above 0 (default 0: not checked), the battery must report `POWER_SUPPLY_STATUS_CHARGING`
  or `FULL` within it. An empty group skips its step and its settle time, so a wheeled robot on a contact
  dock with no hooks goes from `SETTLING` straight to `DOCKED`. A failing hook ends in `FAILED`;
  on the dock, `docking/dock` is refused (undock first). Undocking: `stop_charge`, `release`,
  `release_settle_sec`, back away `undock.distance`. The names are neutral: a legged robot
  sits down in `engage` and stands up in `release`; a wheeled robot may leave both empty. The
  old names `hooks.sit`, `hooks.charge`, `hooks.stand`, `hooks.sit_settle_sec` and
  `hooks.stand_settle_sec` stop the node with an error that names the new one.
- **Safety.** The e-stop or REMOTE ends an attempt (`FAILED`, one zero); while the mux has not
  armed navigation the node sends neutral commands (`pause_reasons: [disarmed]`) and its clocks
  stop. Leaving a moving state publishes one zero, then nothing. **The field still applies**: the
  tag and the dock are in the safety scan, so the leading edge stops `field.margin` plus the
  separation term short of them (about 0.31 m with the defaults). `goal.distance` must leave that
  room (0.75 m default for a 0.40 m front edge); at start the node reads the field values of
  `control_node` and logs an error with the distance it needs when the goal is inside.

| `docking_node`                                                        | Default         |                                      |
| --------------------------------------------------------------------- | --------------- | ------------------------------------ |
| `tag.normal_axis`, `tag.timeout_sec`                                  | `z`, 0.5        | plate normal, s                      |
| `goal.distance`, `goal.direction`                                     | 0.75, `forward` | m from the tag; `backward`: backs in |
| `centering.lateral_tolerance`, `centering.yaw_tolerance_deg`          | 0.03, 2.0       | m, deg                               |
| `approach.speed`, `approach.blind_distance`                           | 0.12, 0.25      | m/s, m                               |
| `settle.distance_tolerance`, `lateral_tolerance`, `yaw_tolerance_deg` | 0.04, 0.03, 4.0 | m, m, deg                            |
| `retry.max_retries`, `retry.backoff_distance`                         | 2, 0.4          | attempts after the first, m          |
| `hooks.engage`, `start_charge`, `stop_charge`, `release`              | `[]`            | the robot driver's Trigger services  |
| `charge.confirm_timeout_sec`, `undock.distance`                       | 0.0, 0.5        | s (0: no check), m                   |

### Charging point

A robot whose own program docks it (the Deep Robotics S10: `/s10/dock` drives it onto its
charging pile) needs no tag: a point in front of the charger is enough. The app's `mark_dock`
(dharma_bridge), or `site/set_charging_point` of the site manager, stores the robot's map pose
as the active site's charging point (`charging_point.json`); `site/status` carries it. `mode`
chooses: `tag` (the tag docking only), `charging_point` (the point only) or `auto` (default):
the site's dock tag when it declares one, else its charging point.

```
GOING ─► ALIGNING ─► PROGRAM ─► DOCKED          (no hooks.start_charge: ALIGNING ─► DOCKED)
UNDOCKING: hooks.stop_charge ─► the robot reports charge_state idle ─► IDLE
```

- **Going** uses the normal navigation and its safety: `planner/go_to` when the site has a map
  (`charging_point.navigation`: `auto` or `planner`), otherwise straight legs through the
  follower (`navigation/set_path` with source `docking`, at most `direct_max_distance`), the
  last one straight onto the point along its heading from `staging_distance` behind it. A
  running planner goal is cancelled first. Navigation must end within `position_tolerance` of
  the point, within `going_timeout_sec`. The e-stop, REMOTE or a site change stop it (FAILED).
- **Aligning.** `settle_sec` of silence (longer than the mux's `nav_timeout_sec`, so the mux
  hands docking the robot), a turn in place on `control/dock_cmd_vel` (`kp_yaw`, `min_yaw_rate`
  to `max_yaw_rate`, `robot.limits`) until within `yaw_tolerance_deg`, then `settle_sec` of
  silence again; at most `align_timeout_sec`. While the mux has not armed docking it sends
  neutral commands (`pause_reasons: [disarmed]`) and the clock stops.
- **Program.** The `hooks.start_charge` services run (S10: `/s10/dock`); from then on the node
  sends nothing, not even a zero: the robot's own program moves it. It follows the driver's
  `charge_state` (`charge.state_topic`, `charge_state` under `robot.driver.namespace`; idle,
  docking, charging, line_charging, undocking, error): DOCKED on `charging`, FAILED when it
  stays `idle` for `program_start_sec`, falls back to `idle`, reports `error` for
  `error_timeout_sec`, or no charging comes within `program_timeout_sec` (0: docked once the
  hooks succeed, no limit for a program taken over). A driver that reports `charge_state`
  decides by it alone: a battery that
  reports charging or full (contacts touching, a cable) docks nothing, and `charging` in
  `docking/status` is `charge_state` `charging`; only without a `charge_state` the battery's
  charging status decides. A failed answer of the hooks (the S10's driver: its robot did not
  answer in time, "the robot may have started") fails docking unless `charge_state` already
  left `idle`; a start after it is followed (below).
- **Undocking** (`docking/undock`): `hooks.stop_charge` (S10: `/s10/undock`), then nothing sent
  until the robot reports `idle` (`undock_timeout_sec`, FAILED otherwise); `undock_distance`
  above 0 then backs straight away at `undock.speed` (default 0: Dharma does not move). Never
  refused for Dharma's e-stop, which does not stop the robot's program (`stop_charge` does;
  Dharma's own back-off fails on the e-stop). A failed answer of `stop_charge` is followed when
  `charge_state` already shows the robot leaving (`undocking`, `idle`). Without `stop_charge`
  hooks and without a `charge_state` (the M20) nothing ends a charge: undocked at once.
- **Cancel** (`docking/cancel`) stops going and aligning (navigation stopped, one zero). It never
  interrupts the robot's program: `the robot's charging program runs: dock_stop stops it`.
- **A program started elsewhere is followed.** A `charge_state` other than `idle` heard first,
  or a change to one (docking_node restarted on the dock, the driver's dock called directly),
  is taken over without a call: PROGRAM, DOCKED, UNDOCKING or FAILED. `line_charging` (charging
  by cable) is no program: docking stays IDLE, and fails when it comes while going or aligning.
- **Refused with one line:** busy (`dock_cancel first`), docked (`dock_stop first`), e-stop,
  REMOTE, mapping, not localized (`localization/pose` older than `pose_timeout_sec`), no site or
  no charging point (`mark_dock sets it`), a `charge_state` other than `idle` (`line_charging`:
  `unplug it first`), a point beyond `direct_max_distance` for straight legs.
- `docking/status` reports `mode` (`tag` or `charging_point`) and `charge_state`;
  `docking/goal` is the point in the map frame. Status goes out every tick while docking
  drives, otherwise on a change and at `status_hz` (2 Hz; at least 0.5 Hz: dharma_bridge drops
  the app's `docking` after `docking.status_timeout_sec`, 3 s, without one).

| `docking_node`                                                                 | Default         |                                 |
| ------------------------------------------------------------------------------ | --------------- | ------------------------------- |
| `mode`                                                                         | `auto`          | `tag`, `charging_point`, `auto` |
| `charging_point.navigation`, `staging_distance`, `direct_max_distance`         | `auto`, 1.0, 15 | m, m                            |
| `charging_point.position_tolerance`, `yaw_tolerance_deg`, `settle_sec`         | 0.25, 5, 1.0    | m, deg, s                       |
| `charging_point.program_start_sec`, `program_timeout_sec`, `error_timeout_sec` | 20, 300, 30     | s                               |
| `charging_point.undock_timeout_sec`, `undock_distance`                         | 120, 0.0        | s, m                            |
| `charge.state_topic`                                                           | `charge_state`  | under `robot.driver.namespace`  |

## Topics and services

| Interface                                                                                                                              | Type                                               |                                                              |
| -------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------- | ------------------------------------------------------------ |
| `planner/go_to`                                                                                                                        | `dharma_interfaces/GoTo`                           | plan to x, y, yaw (map frame), load it and walk              |
| `planner/plan`                                                                                                                         | `dharma_interfaces/PlanPath`                       | plan only                                                    |
| `planner/cancel`                                                                                                                       | `std_srvs/Trigger`                                 | stop walking                                                 |
| `planner/status`, `planner/path`, `planner/costmap`                                                                                    | `PlannerStatus`, `Path`, `OccupancyGrid` (latched) | state, remaining, replans; plan; costmap (`publish_costmap`) |
| `navigation/set_path`                                                                                                                  | `dharma_interfaces/SetPath`                        | give the follower a path                                     |
| `navigation/start`, `stop`, `pause`, `resume`                                                                                          | `std_srvs/Trigger`                                 | run, stop (zero), hold, resume                               |
| `navigation/load_path`                                                                                                                 | `dharma_interfaces/LoadPath`                       | load a route CSV inside `sites_dir`                          |
| `navigation/waypoints`, `navigation/path`                                                                                              | `WaypointPath`, `Path` (latched)                   | the loaded route                                             |
| `navigation/status`                                                                                                                    | `NavigationStatus` (latched)                       | state, pause reasons, index, count, remaining, cross track   |
| `navigation/stop_point`                                                                                                                | `StopPointEvent`                                   | arrived / inspected / departed / skipped                     |
| `navigation/controller`                                                                                                                | `std_msgs/String` (JSON, latched)                  | `controllers`, active `controller`, its `status`             |
| `navigation/controller_plan`                                                                                                           | `nav_msgs/Path` (map frame)                        | the controller's plan, <= 10 Hz in a run                     |
| `navigation/avoidance`                                                                                                                 | `AvoidanceCommand`                                 | avoidance node -> follower                                   |
| `control/nav_cmd_vel` (avoidance node in)                                                                                              | `geometry_msgs/Twist`                              | direction of travel: backward while reversing                |
| `control/nav_cmd_vel`                                                                                                                  | `geometry_msgs/Twist`                              | the follower's command, to the control mux                   |
| in: `map`, `perception/safety_scan`, `perception/sector_scan`, `control/status`, `localization/status`, `battery`, `odom`, `site/tags` |                                                    |                                                              |
| `perception/safety_moving` (in, with `safety.static_enabled`)                                                                          | `dharma_interfaces/SectorScan`                     | the nearest obstacle per sector not known static             |
| `navigation/markers`, `navigation/route_markers`, `navigation/avoidance_markers`                                                       | `MarkerArray`                                      | RViz                                                         |
| `docking/dock`, `docking/undock`, `docking/cancel`                                                                                     | `std_srvs/Trigger`                                 | dock and charge, stop charging and leave, stop               |
| `docking/status`, `docking/goal`                                                                                                       | `DockingStatus` (latched), `PoseStamped`           | state, errors to the dock, attempt, charging; docked pose    |
| docking at a charging point, in: `site/status`, `localization/pose`, `planner/status`, `<robot.driver.namespace>/charge_state`         | `std_msgs/String` (charge_state)                   | the point, the map pose, the robot's charging program        |
| docking at a charging point, calls: `planner/go_to`, `planner/cancel`, `navigation/set_path`, `navigation/start`, `navigation/stop`    | `GoTo`, `SetPath`, `std_srvs/Trigger`              | navigation to the point (source `docking`)                   |

Every name above is relative: it resolves under the node's namespace, so two robots with the
stack in `/robot1` and `/robot2` do not hear each other. Only `/tf` and `/tf_static` stay global.
Hook services (`hooks.*`) resolve the same way: a relative name such as `robot/sit` is called in
the node's namespace, while an absolute name such as `/robot/sit` is the same service for every
robot.
A bringup that runs the stack in a namespace remaps what RViz shows or sends, for example
`planner/path` and the marker topics, or starts RViz in the same namespace.

## Parameters

Defaults live in the configuration dataclasses (`core/config/`); `config/navigation_params.yaml`
holds only notes and a few values. `ros2 param describe <node> <name>` shows the description,
unit and range of every parameter. Values are validated at start and on every `ros2 param set`
(out of range, inconsistent or unknown controller / policy names are rejected with a reason);
safety values (`safety.stop_margin`, `safety.yaw_margin_deg`, `safety.lateral_margin`,
`safety.human_speed`, `safety.pass_margin`, the TF / scan / avoidance timeouts, the hook service names,
`blind.turn_margin_m`, `control_rate`, `control_node`) are read-only at runtime.

The same parameters, typed and checked, are in the Dharma console's menuconfig
([dharma_console](../../system/dharma_console)): `console.py` lists the
nodes with the configurations they declare (entry point `dharma.console`).

| `path_follower_node`                                                         | Default            |                                                                                                         |
| ---------------------------------------------------------------------------- | ------------------ | ------------------------------------------------------------------------------------------------------- |
| `controller`                                                                 | `""`               | any registered controller; its parameters: `<name>.*`; empty: `holonomic` (omni), `pure_pursuit` (diff) |
| `avoidance_mode`                                                             | `""`               | `path_shift` (omni only), `reactive`, `off`, a plugin; empty: by kinematics (see above)                 |
| `speed.cruise`, `speed.approach_speed`, `speed.min_speed`                    | 0.4, 0.15, 0.1     | m/s, never above `robot.limits`                                                                         |
| `speed.accel`, `speed.decel`, `speed.lateral_accel`                          | 0.3, 0.3, 0.3      | m/s², capped by `robot.limits`                                                                          |
| `safety.tf_timeout_sec`, `safety.tf_compensate_sec`                          | 0.5, 0.1           | s                                                                                                       |
| `safety.scan_timeout_sec`, `safety.avoidance_timeout_sec`                    | 0.5, 0.5           | s                                                                                                       |
| `safety.stop_margin`, `safety.blocked_timeout_sec`                           | 0.3, 10.0          | m, s                                                                                                    |
| `safety.lateral_margin`, `safety.human_speed`                                | 0.10, 0.5          | m, m/s; >= the mux `field.*` values                                                                     |
| `safety.pass_margin`                                                         | 0.15               | m, gap to a point passed in the margin; >= `field.margin`                                               |
| `safety.stall_distance`, `safety.stall_yaw_deg`                              | 0.1, 10.0          | m, deg: standing still (BLOCKED)                                                                        |
| `inspection.reverse_distance_m`, `inspection.reverse_speed`                  | 0.0, 0.1           | m (0: off), m/s: back up after a stop point                                                             |
| `safety.off_path_slow`, `safety.off_path_stop`                               | 0.6, 1.5           | m                                                                                                       |
| `path_shift.max_offset`, `path_shift.look_ahead`                             | 0.8, 2.0           | m                                                                                                       |
| `path_shift.max_lead`                                                        | 0.25               | m, committed offset ahead of the robot                                                                  |
| `path_shift.patience_sec`, `path_shift.search_offset`                        | 3.0, 1.5           | s, m: held with no clear offset, search this far                                                        |
| `path_shift.emergency_slide`                                                 | true               | an emergency holds only the forward motion (slide out)                                                  |
| `path_shift.emergency_slide_speed`                                           | 0                  | m/s, fastest slide while an emergency holds (0: any)                                                    |
| `path_shift.centre_room`                                                     | 0.25               | m beside the body: a tighter lane is driven in its middle                                               |
| `path_shift.slide_gain`, `slide_min_speed`, `slide_tolerance`                | 1.5, 0.05, 0.02    | 1/s, m/s, m: slide speed per metre from the offset, slowest slide (deadband), no slide within           |
| `detour.after_sec`, `detour.speed`                                           | 1.5, 0.25          | s stuck before a detour (0.5 at least), m/s on its run                                                  |
| `detour.max_angle_deg`, `detour.length`                                      | 75, 2.0            | deg off the route direction, m of one straight run                                                      |
| `detour.angle_step_deg`, `detour.kp_yaw`, `detour.max_yaw_rate`              | 5, 1.5, 0.6        | deg between candidate headings, 1/s and rad/s turning onto the run                                      |
| `detour.stuck_speed`, `detour.stuck_turn_deg`, `detour.held_sec`             | 0.1, 15, 2.0       | m/s and deg over `after_sec`: stuck; s held: the run ends                                               |
| `backtrack.after_sec`, `backtrack.distance`                                  | 30, 1.0            | s without progress (2 at least), m back along the driven path                                           |
| `backtrack.speed`, `backtrack.max_attempts`                                  | 0.15, 3            | m/s backing up, attempts at one place (then BLOCKED)                                                    |
| `backtrack.kp_yaw`, `backtrack.max_yaw_rate`                                 | 1.5, 0.5           | 1/s, rad/s keeping the driven heading                                                                   |
| `backtrack.look_ahead`, `backtrack.slow_distance`, `backtrack.rear_hold_sec` | 0.3, 0.3, 3.0      | m followed behind, m slower at the end, s rear held: the back-up ends                                   |
| `make_room.enabled`, `make_room.max_distance`, `make_room.margin`            | false, 0.5, 0.05   | [back up before a turn](#make-room) the body has no room for; m at most; m beyond the shortest          |
| `make_room.speed`, `make_room.attempts`, `make_room.timeout_sec`             | 0.15, 2, 8         | m/s (<= `backtrack.speed`, `known_free.unseen_speed`), back-ups at one place, s for one                 |
| `make_room.on_emergency`                                                     | false              | an `EMERGENCY` within 0.5 s of a turn in place backs up for it (off: it holds every motion)             |
| `make_room.pre_turn_distance`, `pre_turn_near`, `pre_turn_min_deg`           | 0, 0.2, 30         | m [backed up first](#pre-turn) (0: off) with something within m of the body, before turns from deg      |
| `retreat.enabled`, `retreat.after_sec`, `retreat.distance`                   | false, 1.0, 0.3    | [back away](#retreat) from an `EMERGENCY` seen s; m, translating only (`wz` 0), needs `known_free`      |
| `retreat.speed`, `retreat.max_angle_deg`                                     | 0.15, 60           | m/s (<= `backtrack.speed`, `unseen_speed`); deg off straight back, away from it (max 75)                |
| `retreat.attempts`, `retreat.timeout_sec`                                    | 2, 6               | retreats at one place (0.5 m on along the route: anew; backtrack still acts), s for one                 |
| `retreat.escape_max_deg`                                                     | 0                  | [escape](#retreat) sideways, then forward: deg off straight back, 0 (off) or `max_angle_deg`..150       |
| `control_node`                                                               | `control_mux_node` | mux whose field the guard is checked against ("": off)                                                  |
| `approach.radius`, `approach.position_tolerance`                             | 0.5, 0.05          | m                                                                                                       |
| `turn.pivot_min_rate`, `turn.coast`                                          | 0 (off), 0.12      | rad/s a [turn in place](#pivot) goes at least (at most `max_wz`) until it brakes; rad it coasts         |
| `join.max_distance`                                                          | 3.0                | m (0: never join)                                                                                       |
| `hooks.start`, `hooks.stop`, `hooks.inspection`                              | `[]`               | `std_srvs/Trigger` services                                                                             |
| `loop_route`, `low_battery`, `critical_battery`                              | false, 0.2, 0.1    |                                                                                                         |
| `battery_scale`                                                              | 1.0                | `battery` percentage times this is 0..1 (0..100: 0.01)                                                  |
| `pose_wait_sec`                                                              | 2                  | s, `navigation/start` waits for the robot pose                                                          |
| `blind.turn_margin_m`                                                        | 0.10               | m a turn may swing the body into a direction without data (per robot, same on `planner_node`)           |
| `safety.check_measured`                                                      | false              | also guard the measured motion (coasting, creep, drift)                                                 |
| `safety.measured_deadband`                                                   | 0.05               | m/s of measured motion beyond the command ignored (sway); above it the excess is guarded                |
| `safety.static_enabled`, `static_lateral_margin`, `static_pass_margin`       | false, 0.06, 0.07  | [static rule](#static-obstacles) (`perception/safety_moving`); m to static ones, <= the others          |
| `safety.static_slow_distance`, `safety.static_slow_speed`                    | 0.5, 0.3           | m (0: off), m/s: speed cap near a static obstacle (someone may stand still)                             |
| `path_shift.static_clearance`, `path_shift.static_max_offset`                | 0.06, 0            | m beside the body to static obstacles; m furthest when only static ones block (0: off)                  |
| `known_free.enabled`, `known_free.unseen_speed`                              | false, 0.3         | known-free rule on `perception/safety_unseen`; m/s toward unseen space (ISO 3691-4: at most 0.3)        |
| `known_free.turn_margin`, `known_free.margin`, `known_free.max_age_sec`      | 0.04, 0, 0.5       | m a turn may swing into unseen space, m kept to it, s older than the scan: inactive (as the mux)        |
| `known_free.turn_drift_rate`                                                 | 0 (off)            | rad/s: fastest turn while unseen space lies within `robot.limits.turn_drift` (as the mux)               |
| `known_free.turn_unseen_cap`                                                 | false              | a turn into unseen space goes at `unseen_speed` at its fastest point, not refused (as the mux)          |
| `holonomic.heading_follows_motion`, `holonomic.heading_follows_unseen`       | 0, 0               | share of the heading toward the motion while path shift slides; the share toward unseen space           |

| `planner_node`                                                                 | Default       |     |
| ------------------------------------------------------------------------------ | ------------- | --- |
| `costmap.resolution`, `costmap.margin`, `costmap.inflation_radius`             | 0.1, 0.1, 0.8 | m   |
| `search.goal_tolerance`, `search.start_escape`                                 | 0.5, 1.0      | m   |
| `monitor.arrival_tolerance`, `monitor.replan_after_sec`, `monitor.max_replans` | 0.35, 3.0, 5  |     |
| `use_live_obstacles`, `tf_timeout_sec`, `pose_wait_sec`                        | true, 0.5, 2  |     |
| `blind.turn_margin_m`                                                          | 0.10          | m   |

`path_loader_node`: `sites_dir` (`dharma_utils.io.SITES_DIR`, `~/dharma/map`), `route`,
`remember_file`, `process`, `processing.*`. `obstacle_avoidance_node`: `policy` (`vfh`), `shared.safe_distance`,
`shared.emergency_distance` (0.35 m from the leading edge of the footprint: the front, the rear
while reversing), `shared.emergency_cone_deg`, `shared.smoothing` (filters steering
and speeding up, never braking), `shared.body_margin` (0.15 m beside the body on a chosen
heading), `shared.window_deg` (180°, around the direction of travel), `<policy>.*`.

## Launch

```bash
ros2 launch dharma_navigation navigation.launch.py robot_params:=<robot.yaml> params_file:=<overrides.yaml>
ros2 service call /navigation/load_path dharma_interfaces/srv/LoadPath "{path: lab/routes/tour.csv}"
ros2 service call /navigation/start std_srvs/srv/Trigger
ros2 service call /planner/go_to dharma_interfaces/srv/GoTo "{x: 8.0, y: 4.0, yaw: 1.57}"
```

Arguments: `params_file`, `robot_params`, `use_sim_time`, `log_level`, `battery_topic`,
`odom_topic`, `sites_dir` (the routes directory of `path_loader_node`; empty: its default),
`docking` (default false: no `docking_node`; `docking:=true` starts it, for a robot with a dock).
Parameters are passed as `[package defaults, robot_params, params_file]` (empty arguments are
skipped), then the set launch arguments (`use_sim_time`, `sites_dir`), which win on every
distro. `use_sim_time` takes true / 1 / yes / on or false / 0 / no / off; another word, or a
`robot_params` or `params_file` that does not exist, stops the launch with an error; every node respawns (Humble and Jazzy; on Foxy a crashed node stays down and health
reports it).

The defaults key each node's section `/**/<node>`, so the launch file works inside a
`PushRosNamespace` group: the nodes then run as `/<namespace>/<node>` and still read them (on
Foxy, which matches only `/**` and the full name, the launch file hands each node a copy of
every file). rcl keeps one section per name across the files (defaults, then `robot_params`,
then `params_file`), a later file's values laid over the earlier ones of the same name, and
applies the sections that match the node in the order their names first appear. The defaults
name an empty `/**` first and `/**/<node>` second, so on Foxy, Humble and Jazzy the order is
fixed whatever the file order: `/**`, then `/**/<node>`, then the node's full name
(`/planner_node`, `/robot1/planner_node`; the bare `planner_node` is the full name at the root
and matches nothing in a namespace). A later section wins; for the same section the later file
wins. So:

- To override a default, write it under the node's full name. That beats every other section
  in any file, and in `params_file` it beats `robot_params`.
- A `/**/<node>` entry beats the defaults and `/**`, but loses to the node's full or bare name
  in any file, an earlier one too.
- A `/**` entry (the robot profile) never changes a value that the defaults or a node section
  set; it only adds the values they leave out (`robot.*`).

The set launch arguments win over every file. On Foxy, one file must not name the same node
both as `/**/<node>` and by its full name: the launch stops with an error.

## Test

`colcon test --packages-select dharma_navigation`: `test/unit` (core without ROS: planning,
path, controllers, avoidance including 360° scans, path shift, follower state machine, held
robot, back-up and safety on a kinematic robot), `test/ros` (every node in-process),
`test/test_style.py` (package conventions).

## Build

Needs [`dharma_utils`](../../core/dharma_utils) and
[`dharma_interfaces`](../../core/dharma_interfaces), in the same workspace; the robot is driven
through [`dharma_control`](../dharma_control).

```bash
cd Dharma                          # the hub workspace: the stack is in src/dharma
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to dharma_navigation dharma_control
colcon test --packages-select dharma_navigation && colcon test-result --verbose
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one folder per part in the hub:
[utils](../../core/dharma_utils) ·
[interfaces](../../core/dharma_interfaces) ·
[odometry](../../estimation/dharma_odometry) ·
[localization](../../estimation/dharma_localization) ·
[perception](../../perception/dharma_perception) ·
[mapping](../../estimation/dharma_mapping) ·
**navigation** ·
[control](../dharma_control) ·
[neupan](../dharma_neupan) ·
[health](../../system/dharma_health) ·
[console](../../system/dharma_console) ·
[bringup](../../system/dharma_bringup) ·
[bridge](../../system/dharma_bridge) ·
[rviz](../../tools/dharma_rviz) ·
[sim](../../tools/dharma_sim).

A robot runs a Dharma release (a checkout of a hub tag) with its own config folder
and passes its robot and site values in its own parameter files, on top of the package defaults
in `config/`. Releases follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_navigation is released under the [Apache License 2.0](LICENSE).
