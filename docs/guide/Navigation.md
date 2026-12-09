# Navigation

`dharma_navigation` takes the robot to a pose or along a taught route. It never commands the
robot directly: the follower publishes `control/nav_cmd_vel` and the [control mux](Safety.md)
decides what reaches `cmd_vel`.

| Node                      | Role                                                                                      |
| ------------------------- | ----------------------------------------------------------------------------------------- |
| `planner_node`            | `planner/go_to {x, y, yaw}`: plan on `/map`, hand the path to the follower, replan        |
| `path_loader_node`        | `navigation/load_path`: read a route CSV inside `sites_dir`, resample, smooth, publish it |
| `path_follower_node`      | join the route, follow it, final approach, stop points, pause reasons, safety supervisor  |
| `obstacle_avoidance_node` | a reactive policy on `perception/sector_scan` -> `navigation/avoidance`                   |
| `docking_node`            | `docking/dock`: centre on the dock tag, walk in, sit, start charging; `docking/undock`    |

## Go to a pose

```bash
ros2 service call /planner/go_to dharma_interfaces/srv/GoTo "{x: 8.0, y: 4.0, yaw: 1.57}"
ros2 service call /planner/cancel std_srvs/srv/Trigger
```

The planner builds a costmap from `/map` with radii from the [footprint](Robot-Profile.md): cells
closer than the inscribed radius + `costmap.margin` are lethal; up to the circumscribed radius
the **oriented footprint** is checked at the heading the robot will have, so a door narrower than
the body is refused. A\* with line-of-sight shortcuts that never cut corners or diagonal pinches;
a goal inside an obstacle moves to the nearest cell where the robot fits. Arrival is tested
against the goal the plan really ends at. `BLOCKED` or `OFF_PATH` plans again with the obstacles
of the safety scan, up to `monitor.max_replans`; a blind scan is never read as clear. Every
failure stops the follower.

## Follow a route

```bash
ros2 service call /navigation/load_path dharma_interfaces/srv/LoadPath "{path: lobby/routes/<route>.csv}"
ros2 service call /navigation/start std_srvs/srv/Trigger
```

- **Start:** beside the route the robot walks onto it first (`JOINING`, up to
  `join.max_distance`); further away the start is refused.
- **Progress** is searched in a short window ahead and capped per tick, so a parallel leg never
  captures it.
- **Speed profile:** curvature limit, approach speed at stop points, and the braking model
  before every stop; acceleration limited by a forward pass.
- **Stop points:** final x / y / yaw approach, `ARRIVED`, optional inspection hook, dwell,
  `DEPARTED` (`navigation/stop_point`).
- **Loop routes** (`loop_route`) start the next lap unless the battery is low.

![Follower states](../diagrams/svg/follower_fsm.svg)

| State          | Meaning                                            |
| -------------- | -------------------------------------------------- |
| `INACTIVE`     | not running; one zero command on entering it       |
| `JOINING`      | walking onto the route                             |
| `FOLLOWING`    | following                                          |
| `APPROACHING`  | final approach to a stop point or the goal         |
| `DWELLING`     | at a stop point (the timer is frozen while paused) |
| `PAUSED`       | a pause reason holds: zero every tick              |
| `BLOCKED`      | no progress for `safety.blocked_timeout_sec`       |
| `OFF_PATH`     | too far from the route: stopped, start again       |
| `GOAL_REACHED` | at the end of the route                            |

**Pause reasons:** `operator` (`navigation/pause`, cleared by `navigation/resume`), `estop`
(sticky: cleared only by `navigation/resume` after the release), `remote` (while the mux is in
REMOTE), `localization` (while not localized), `battery` (below `critical_battery`).

**Holds** (zero every tick, named in the status message): `TF_STARTING`, `TF_STALE` (pose older
than `safety.tf_timeout_sec`; between `safety.tf_compensate_sec` and the timeout the pose is
predicted with the odometry twist), `TF_CLOCK` (a pose from the future), `SCAN_STALE`,
`SCAN_BLIND`, `AVOIDANCE_STALE`, `EMERGENCY`.

## Obstacles

Two ways to pass obstacles (`avoidance_mode`):

- **`path_shift`** (holonomic robots, default): slide sideways along a line parallel to the
  route, up to `path_shift.max_offset`, keep the side, return after `path_shift.return_delay_sec`.
  The speed is limited by the free distance at the target offset, the commanded offset and the
  measured offset with the braking model. Near a stop point it waits instead of passing.
- **`reactive`**: the avoidance node's policy (`vfh` by default; `braitenberg`,
  `potential_field`, `follow_gap`) bends the command with a heading offset (rad) and a yaw-rate
  bias (rad/s), the same way in every controller; an obstacle inside the emergency cone stops.

`off` passes nothing. The modes are plugins: an outside package adds its own (a local planner, for
example) through the `dharma.avoidance_modes` entry point group, see the package README.

A mode takes its parameters like a controller or a policy: its `Config` dataclass appears on
`path_follower_node` as `<mode>.*`, and changing them restarts the selected mode on the same
route and progress. The built-in modes have none of their own: `path_shift` uses the follower's
`path_shift.*`, `reactive` the avoidance node's `policy` and `shared.*`.

Every command (following, joining, approach) also passes the **motion guard**: limited along its
direction by the 360° safety scan with the footprint and the braking model.

## Docking and charging

`docking_node` docks onto a charger marked by a fiducial tag. It runs with the bringup's
`docking:=true`; the example config folder turns it on for the simulator in `bringup.yaml`
(`sim: {docking: true}`). The dock is the active site's tag with `"role": "dock"` in its
`tags.json` ([Mapping and Sites](Mapping-and-Sites.md)): `docking_node` reads the site's tags on
`site/tags` and docks onto that tag's TF frame, so a site switch changes the dock with the site.
`docking/dock` is refused, naming the site, until `site/tags` has arrived and when the site
declares not exactly one dock tag. The tag detector publishes the dock tag as a TF frame: by
default dharma_perception's `aruco_detector_node`, which sees the dock tag only when the site's
`tags.json` declares it with an `id`, a `family` and a `size`, or `apriltag_ros` with
`fiducials_detector:=apriltag` (its `tag.ids`, `tag.frames` and `tag.sizes` set to the site's
`tags.json`; see [Localization](Localization.md)). Drive to a
pose in front of the dock first (`planner/go_to`, the tag in view), then:

```bash
ros2 service call /docking/dock std_srvs/srv/Trigger     # stops the follower, then docks
ros2 topic echo /docking/status                          # dharma_interfaces/DockingStatus
ros2 service call /docking/undock std_srvs/srv/Trigger   # stop charging, release, back away
ros2 service call /docking/cancel std_srvs/srv/Trigger
```

```
SEARCHING ─► CENTERING ◄─► APPROACHING ─► SETTLING ─► ENGAGING ─► CHARGING ─► DOCKED
    └─── a failed attempt: BACKING_OFF ─► SEARCHING (retry.max_retries), then FAILED
UNDOCKING: stop_charge hooks ─► release hooks ─► back away undock.distance ─► IDLE
```

1. **Centre.** The docked pose is `goal.distance` in front of the tag on its normal, facing it
   (`goal.direction: backward` backs in with a rear camera). An omni / legged robot slides and
   turns until it is within `centering.lateral_tolerance` and `centering.yaw_tolerance_deg` of
   the approach line, for `centering.hold_sec`; a diff robot turns toward the line.
2. **Approach** at up to `approach.speed`, kept centred; drifting beyond
   `centering.realign_lateral` / `realign_yaw_deg` stops it and it centres again. Detections are
   folded into a dock estimate in the odom frame (smoothed, outliers rejected); within
   `approach.blind_distance` the estimate freezes, so the camera may lose the tag at the end.
3. **Settle** for `settle.time_sec`, then check the pose against a fresh look at the tag
   (`settle.*` tolerances). Off: back off `retry.backoff_distance` and try again.
4. **Engage and charge:** the robot driver's `hooks.engage` (a legged robot sits on the
   contacts) and `hooks.engage_settle_sec`, then `hooks.start_charge` (`std_srvs/Trigger`). An
   empty hook group skips its step and its settle time, so a wheeled robot on contacts goes from
   SETTLING to DOCKED. With `charge.confirm_timeout_sec` > 0 it then waits that long for `battery`
   to report `POWER_SUPPLY_STATUS_CHARGING` or `FULL`; the default 0 does not wait (dharma_sim's
   `config/stack.yaml` sets 30 s, the simulated battery reports charging). Undocking runs
   `hooks.stop_charge`, then `hooks.release` (stand up) and `hooks.release_settle_sec`. The old
   names `hooks.sit`, `hooks.charge`, `hooks.stand` and their `*_settle_sec` stop `docking_node`
   at start with the new name.

Safety: the commands go to `control/nav_cmd_vel` like the follower's; the e-stop or REMOTE ends
an attempt (FAILED, one zero), a mux that has not armed navigation gets neutral commands, and a
robot commanded but not moving for `supervision.stall_timeout_sec` (held by the field) fails
the attempt. **The protective field still applies:** the tag and the dock are in the safety
scan, so the leading edge stops `field.margin` plus the separation term (about 0.31 m with the
defaults) before them. `goal.distance` must leave that room (default 0.75 m with a 0.40 m
front); `docking_node` reads the mux's field values at start and logs an error with the
distance it needs when it does not.

### Docking at a charging point

A robot whose own program docks it (the Deep Robotics S10's auto-charge, the driver's `dock`
service of the [Driver Contract](Driver-Contract.md#services)) needs no tag. Its site holds a
charging point instead: the pose in front of the charger from which the robot's program finds
the pile, marked once with the app's **Mark dock** (`mark_dock`, which stores the robot's map
pose through `site/set_charging_point`; [Mapping and Sites](Mapping-and-Sites.md)). With
`mode: auto` (default) `docking/dock` uses the site's dock tag when it declares one and the
charging point otherwise (`mode: charging_point` always, `tag` never):

```
GOING ─► ALIGNING ─► PROGRAM ─► DOCKED          (no hooks.start_charge: ALIGNING ─► DOCKED)
UNDOCKING: hooks.stop_charge ─► the robot reports charge_state idle ─► IDLE
```

1. **Go** to the point with the normal navigation, the protective field and avoidance included:
   `planner/go_to` when the site has a map, otherwise straight legs through the follower whose
   last one runs onto the point along its heading (`charging_point.*` in the dharma_navigation
   README).
2. **Align**: wait `charging_point.settle_sec`, turn in place until within
   `charging_point.yaw_tolerance_deg` of the point's heading, wait again.
3. **Program**: call `hooks.start_charge` (S10: `/s10/dock`), then send **nothing**, not even a
   zero: the robot's program moves it onto the charger, and docking_node only follows the
   driver's `charge_state` until it reports `charging` (DOCKED), or fails on a timeout or an
   `error`. The word decides, not a battery that reports charging or full. A robot without a
   charging command (the M20) has no `start_charge` hook and is DOCKED once aligned.
4. **Undock** (`docking/undock`, the app's **Undock**): call `hooks.stop_charge` (S10:
   `/s10/undock`), then wait, again without a command, until `charge_state` is `idle`. It is
   never refused for Dharma's e-stop, which does not stop the robot's own program: during the
   program `docking/undock` is the way to stop it. Without `stop_charge` hooks and without a
   `charge_state` (the M20) the robot is undocked at once.

`docking/cancel` stops going and aligning; it never interrupts the robot's program (use
`docking/undock`). A program started outside Dharma, or running when docking_node starts, is
followed. The app shows docking (Mark dock, Dock, Undock, Cancel, the state) when the bridge
offers `dock_start`, that is while docking_node runs.

With localization's `dock.enabled` (the S10 profile) the robot resting on its pile after a
docking is localized from the site's docked pose, so the charging point and the routes keep
their frame across reboots and driver restarts ([Localization](Localization.md#on-the-dock)).

### A patrol from the dock

Most patrols start with the robot on its dock and end there. The app's command `dock_patrol`
(dharma_bridge, [its README](../../src/dharma/system/dharma_bridge/README.md#dock-patrol)) runs
the loaded route that way, the whole sequence in the bridge:

```
undocking ─► starting ─► patrolling ─► returning ─► docking ─► docked
any phase ─► failed (an e-stop, a step that fails) | cancelled (nav_stop, dock_cancel)
```

- It is refused before anything moves when it cannot work: no charging point, not localized, no
  route loaded, docking under way, an e-stop, REMOTE, a route running, a critical battery.
- On the dock it calls `docking/undock`, then waits until the robot has stood off the dock
  (`docking` `idle`, `charge_state` `idle`) for `docking.patrol_settle_sec` (6 s: the S10
  driver ignores commands for 5 s after its charge task), then for AUTO and localization. Off
  the dock the route starts at once.
- The route is the one the app shows (`navigation/waypoints`), given to the follower again with
  `navigation/set_path`: since the last docking the follower holds docking's legs.
- When the route reaches `GOAL_REACHED` (a loop route after its last lap) it calls
  `docking/dock`, then follows docking to `docked`.
- An e-stop ends it at once and nothing follows it (the route is stopped too); `nav_stop` (the
  app's end) or `dock_cancel` ends it as `cancelled`. A route or docking that fails ends it too,
  and the robot stays where it is: `dock_start` brings it home.
- It does not need the app: a lost link drops only the command's answer, the robot finishes and
  docks, and the next session sees the phase in the state (`dock_patrol`). A restart of the
  bridge ends it.

## Controllers

`controller`: `holonomic` (default), `pure_pursuit`, `pid`, `lqr`, `stanley`, `mppi`. Each has
its parameters under `<name>.*`; the controller can be switched at runtime. An outside package adds
its own through the `dharma.controllers` entry point group (the manual's development chapter has a
complete example package).

`neupan` ([dharma_neupan](../../src/dharma/navigation/dharma_neupan/README.md), omni robots) is
NeuPAN, a neural proximal MPC that drives the route around the safety scan's points itself (by
default no path shift while it drives), with a DUNE model trained for the robot's body (the
S10's is packaged). It is a controller plugin of its own package, offered only where NeuPAN,
PyTorch and cvxpy are installed with pip (not rosdep; NeuPAN is GPL-3.0, see the package
README); the app switches to it with `set_controller` while no route runs. The protective field
and the guard check its commands as any controller's.
