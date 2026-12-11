# Changelog

All notable changes to the Dharma hub. Format: [Keep a Changelog](https://keepachangelog.com),
versions follow [SemVer](https://semver.org).

## [Unreleased]

### Added

- `field.pivot_hold.*` on `control_mux_node` (off by default): a turn in place, REMOTE and AUTO,
  translates back to where it began from the odom -> base TF (a gain on the displacement plus
  the robot model's creep reversed, capped at `max_speed`), so a legged robot that creeps while
  it turns stays in place instead of walking a circle. No correction on a stale or missing pose;
  the protective field checks the held command like any other and the plain turn goes out where
  the field would turn the held one slower. Changeable while running.
- `field.pivot_min_rate` on `control_mux_node` (0: off): an operator's slow turn in place
  (REMOTE) goes at least at this rate, so a legged robot that creeps while turning stays in
  place instead of walking a circle; the protective field and the known-free rule check the
  faster turn and may still slow or stop it. AUTO is untouched.
- Known-free rule for robots with space no sensor sees (a LiDAR only at the front and the rear
  leaves a slab beside the body that the safety scan reads as free). Off by default
  (`known_free.enabled` on `control_mux_node` and `path_follower_node`): with it on, both read
  `perception/safety_unseen` (`dharma_interfaces/SectorScan` in the layout of the safety scan,
  no new message type: per sector where space stops being known free) and limit every command
  with one function, `dharma_utils.safety.known_free_limit`: the unseen boundary is a phantom
  person under the field's separation model, a translation whose braking sweep enters unseen
  space is capped at `known_free.unseen_speed` (0.3 m/s, ISO 3691-4:2023 4.8.2.1 e) i)), turns
  are slowed so the swept body enters it by at most `known_free.turn_margin` (0.04 m), a moving
  turn so its braking arc keeps to that; with `known_free.turn_drift_rate` (0: off) a turn whose
  `robot.limits.turn_drift` would carry the body into unseen space goes at most at that rate.
  Path shift never slides into space not known free (its held slides and the controller's own
  strafe toward the offset alike), and `holonomic.heading_follows_unseen` turns the robot toward
  where it goes instead. A missing or stale `safety_unseen` (`known_free.max_age_sec` behind the
  safety scan) leaves the rule inactive with a warning and WARN on `diagnostics` (never ERROR or
  a stop); an invalid one counts as unseen everywhere, a WARN too. For `health/status` a profile
  adds `perception/safety_unseen` to the health monitor's `sensors.topics`. REMOTE keeps the
  rule with `field.unseen_in_remote` (default true).
- The parts of `robot.body.boxes` beyond the footprint rectangle (a LiDAR guard bar, a bumper)
  are kept clear by every motion check like the body (swept path, turning room, braking arcs and
  curved commands of the field, the known-free rule), so the protective field reaches the tip of
  a guard bar. `robot.body.boxes` is their one description: the motion checks read their floor
  plane, perception the whole box.
- `robot.limits.turn_drift` and `robot.limits.turn_front_clearance` (0 by default): every turn
  check (motion guard, mux field, detour, rejoin) keeps the footprint grown by the drift a legged
  robot wanders while turning in place, and a gap ahead of the front edge.
- Non-pivot turns: `robot.limits.turn_forward_left` / `turn_forward_right`,
  `turn_lateral_left` / `turn_lateral_right` (m/s) and `turn_settle_time` (s), 0 by default
  (nothing changes). A body that walks on while it turns in place (the S10: 0.075 m/s forward
  median, right turns more, drifting left) turns about a centre `(-vy, vx) / max(|wz|, 0.3)`
  and creeps on `vx * settle` after the turn. The real creep is anything up to that, so every
  turn check (guard, mux field, detour, rejoin, the known-free rule) takes the least room over
  centres sampled from `base_link` to the full one; such a body turns no slower than 0.3 rad/s
  (refused instead), and a cut turn is checked again at the rate it is cut to, the same in the
  follower and the mux.
- Rate-aware turn creep: `robot.limits.turn_creep_fast_rate` (0: off, nothing changes) and
  `turn_creep_fast_scale`. The forward creep falls with the turn rate, so a fast turn is checked
  about its own, smaller circle; the slow rates of its ramp-up and braking are swept
  (`w / max_yaw_accel` each way) instead of the room at 0.3 rad/s, in the guard, the mux field
  and the known-free rule alike. Planned turns stay at 0.3 rad/s.
- `known_free.turn_unseen_cap` (off by default): a turn whose sweep enters unseen space is capped
  at the rate whose fastest swept point moves at `known_free.unseen_speed`
  (`known_free.turn_drift_rate` at most), as a translation is, not refused (the S10's standing
  unseen band beside the body refused every REMOTE pivot).
- `turn.pivot_min_rate` on `path_follower_node` (0: off): in AUTO a turn in place (onto the
  goal, stop or joining yaw, at a corner, onto a detour, the controller's own turn while held)
  goes at least at this rate, so a legged robot that creeps while turning stays in place instead
  of walking a circle, until a stopping profile (`robot.limits.max_yaw_accel`, `turn.coast`)
  brakes it onto the heading without overshoot; the guard, the known-free rule and the mux field
  check the faster turn and may still slow or stop it. Turns while driving are untouched.
- Making room before a turn (`make_room.*` on `path_follower_node`, off by default): when the
  guard refuses a turn in place the follower needs (onto the approach yaw, the route heading,
  at a corner, onto a detour), the robot backs up straight, heading kept, by the shortest
  distance after which the modelled turn fits (`dharma_utils.safety.backup_for_turn`), only
  into space known free behind (not at all while `safety_unseen` is stale), then turns. It ends
  on the signed distance backed, never because the obstacle ahead vanished; bounded by
  `make_room.max_distance`, `attempts` and `timeout_sec`, then backtrack takes over. An
  `EMERGENCY` still holds every motion unless `make_room.on_emergency` (off).
- Backing up a little before a turn in place with something near
  (`make_room.pre_turn_distance`, `pre_turn_near`, `pre_turn_min_deg` on `path_follower_node`,
  off by default): the legs swing beyond the modelled body, so a turn of 30 deg or more with a
  seen obstacle within `pre_turn_near` of the body backs up that distance first, even when the
  turn fits, when that gives the turn more room; once per place, only into space known free; in
  open space, or with something beside that backing up does not clear, it turns at once. Every
  `make_room.*` is live: `ros2 param set /path_follower_node make_room.enabled false` (or the
  robot's `~/.dharma/tuning.yaml`) switches it off, a back-up going on stops at once.
- Retreating from an emergency (`retreat.*` on `path_follower_node`, off by default): an
  `EMERGENCY` seen for `retreat.after_sec` (1 s) backs the robot `retreat.distance` (0.3 m)
  away, translating only (no yaw), straight back or diagonally back up to
  `retreat.max_angle_deg` (60) on the side away from the obstacle; with no way back and
  `retreat.escape_max_deg` set (0: off) sideways, then diagonally forward, never toward it;
  only with the known-free rule on, into space known free for the whole distance, held on its
  line against creep; it ends on its distance, never because the obstacle vanished, at most
  `retreat.attempts` (2) per place (a replan keeps the count), after which backtrack still
  backs up as before. Live:
  `ros2 param set /path_follower_node retreat.enabled false` stops one going on at once. The
  control mux is unchanged: its field checks a retreat along its own sweep.
- `holonomic.heading_follows_motion` (0 by default): the heading turns that share toward the
  motion while path shift slides past an obstacle, instead of crabbing.
- `field.min_gap` (0: off): the floor of `field.margin`, `lateral_margin` and the REMOTE stop gap;
  `field.min_yaw_gap` (rad, 0: off) the floor of `yaw_margin`. Smaller sizes, from the app's
  `field_size` too, are raised and logged at WARN, and the field view's `settings` lists them
  under `raised` (given and used).
- `safety.check_measured` (off by default): the follower's guard also checks the measured motion
  the command does not ask for (creep while sliding, coasting after a stop) beyond
  `safety.measured_deadband` (0.05 m/s, so a legged body's sway is ignored) and stops the
  translation while that excess has no room.
- `path_shift.emergency_slide_speed` (0: any): the fastest slide while an emergency holds the
  forward motion.
- Bringup margin checks: `safety.pass_margin` below `field.margin`, `field.margin` and
  `robot.limits.turn_front_clearance` inside the LiDAR self-filter band; at launch they also run
  with the robot's tuning file (`~/.dharma/tuning.yaml`), so a size the app shrank is warned.
- The tags in view, by name, and tag localization on request. dharma_bridge's state carries
  `tags_seen`, the names of the site's tags the camera sees now (their detection at most 1 s
  old), for the app to label them by name only, never by id. The command `tag_localization
{mode}` chooses `manual` (tags localize the robot only on `localize`, the app's button:
  localization's `tag.auto_localize` and `tag.auto_correct` off) or `auto` (both on), kept in
  the robot's tuning file like `field_size`; without args it answers the mode. The RViz labels
  of `localization/tag_markers` show the tag's name too (the frame only for a tag without one).
- Tags recorded from the app, by name. The operator enters a tag's name, marker id and size in
  DharmaController, then records it: dharma_bridge's `record_tag` declares the tag in the active
  site's `tags.json` through the site manager (`site/declare_tag`; AprilTag `tag36h11` only, TF
  frame `tag36h11:<id>`), localization's `localization/record_tag` waits for it in view
  (`tag.record_wait_sec`, 10 s) and records it alone with the quality rules of `record_tags`, and
  the answer carries the saved tag with its map pose. A failed recording keeps the declaration
  and says so. `replace` declares a tag anew without its pose, so a surveyed tag that localizes
  the robot (refused as circular) is surveyed anew once the robot is localized again without it.
  `edit_tag` (a new name keeps the pose, another id or size clears it) and `delete_tag` change a
  site's tags; the bridge state's `tags` lists them (on a change and every second), as
  `site/tags` now carries each tag's name and map pose. Each site keeps its own tags: loading
  another site shows its tags. `tags.json` takes an optional `name` per tag; a file without
  names loads as before (each tag goes by its frame), and a pose without declaration under
  `tag36h11:<id>` becomes the tag `record_tag` declares with that id (`edit_tag` gives such an
  entry no id or size alone). The site manager and
  localization rewrite `tags.json` under one lock, and a recording never writes a pose back for
  a tag deleted or changed meanwhile. The brief for the app: `docs/briefs/tag-record.md`.
- `dharma_neupan` (`src/dharma/navigation`): NeuPAN, a neural proximal MPC on the raw obstacle
  points, as the path controller `neupan` of the follower for omni robots, first the DEEP
  Robotics Lynx S10 Pro (its DUNE model is packaged). It drives the route around the safety
  scan's points itself (a free lane beside the route as NeuPAN's initial path, never backing off
  along the route, held when a solve fails or is late), drives along NeuPAN's plan between
  solves too (its velocity at that moment plus `neupan.plan_gain` per metre off it), caps its
  speed along the route to the follower's and the part across it on its own to the robot's
  `max_vy` (on the S10 a swerve at 0.8 m/s cruise keeps 0.62 m/s forward, 0.38 when the whole
  velocity was scaled into `max_vy`), solves anew after a pause or hold, plans for the app's
  controller plan stream and reports `{solve_ms, min_distance, ok, lane}` as the bridge state's
  `neupan`. The follower counts off path and progress from its lane once the robot comes near
  it (at most `path_shift.max_lead` ahead), so passing an obstacle 0.6 m or more beside the
  route no longer slows it to `speed.min_speed`, nor does the swerve onto the lane. NeuPAN
  (GPL-3.0), PyTorch and cvxpy stay optional and outside the repository: a robot installs them
  with pip (the package README has the S10 recipe), rosdep and CI do not; without them `neupan`
  is not offered. The package is Apache-2.0 as the rest of Dharma; a robot image that ships
  NeuPAN with Dharma is a combined work under the GPL-3.0 (README, License). Its parameters are
  in the manual's reference.
- FAST-LIO for a LiDAR that is not a Livox, such as the two RoboSense Airy of the DEEP Robotics
  Lynx S10. `external.repos` pins FAST_LIO at `dc16a04` of the DarmawanRobotics fork (on branch
  `feat/robosense-airy` of the open pull request #1 into its branch `dharma`): a RoboSense input
  (`preprocess.lidar_type` 5, which reads the float64 absolute `timestamp` of each point and
  starts the scan at its earliest point, so a cloud merged from several LiDARs is de-skewed too),
  livox_ros_driver2 optional (without it FAST-LIO builds without the Livox `CustomMsg` input) and
  the S10's `config/s10_airy.yaml`. `scripts/setup.sh install fast_lio` imports FAST_LIO of
  `external.repos` alone, so such a robot needs neither livox_ros_driver2 nor Livox-SDK2. The
  robot describes its LiDAR as `pointcloud2` and names a FAST-LIO file of its own in
  `robot.odometry.params_file` (the S10: `fast_lio/config/s10_airy.yaml`): the guide's Robot
  Profile (FAST-LIO with a LiDAR that is not a Livox), New Robot and dharma_odometry's README say
  how. On the S10 Pro (RK3588) FAST-LIO publishes `/Odometry` at 10 Hz on about a quarter of an
  A76 core, and the pose of the docked robot stayed within 1 cm over 45 s.
- Pin a running process (`taskset -apc <cpus> <pid>`), not its start: a `taskset` with a file
  capability (the S10 Pro's: `cap_sys_nice=ep`) runs in secure-execution mode, its loader removes
  `LD_LIBRARY_PATH` from the environment, and a ROS program started by `taskset -c` does not find
  its libraries (dharma_bridge's README, Troubleshooting).
- Path controllers of other packages can drive straight off the scan points (such as
  `dharma_neupan`, above): dharma_navigation's controller hooks (`avoids`, `unavailable()`,
  `planned`, `status`), the follower's
  `navigation/controller` and `navigation/controller_plan`; dharma_bridge's `controllers`,
  `controller` and the controller's status in the welcome and state, the `set_controller {name}`
  command (refused while a route runs) and the controller plan stream `M_NP_NA_1` (type 7).
  The protective field and the follower's guard check every controller's commands unchanged.
- The app sees path shift: the follower's `navigation/controller` carries
  `path_shift: {active, offset, target, limit}` and dharma_bridge puts it in the state as
  `path_shift`: whether path shift passes obstacles on the loaded route (false under `neupan`,
  which avoids by itself), the committed and the target offset (m, +left of the route, 0
  between runs) and `path_shift.max_offset` (`search_offset` while it searches).
- A patrol that starts and ends on the dock: dharma_bridge's `dock_patrol` leaves the dock
  (`docking/undock`, then the robot stands off it 6 s), runs the loaded route, and docks at the
  site's charging point when the route is done, the whole sequence in the bridge, so a lost link
  does not strand the robot halfway. It refuses up front with the reason (no charging point, not
  localized, no route, docking under way, e-stop, REMOTE, ...), ends at once on a STOP (nothing
  follows it) or on the app's `nav_stop` / `dock_cancel`, keeps `nav_pause` / `nav_resume`
  working, and reports `dock_patrol: {phase, message, route}` in the state. See
  docs/guide/Navigation.md (A patrol from the dock) and the dharma_bridge README (Dock patrol).
- The app shows a map, the live LiDAR and the protective field together. dharma_bridge streams
  two new layers, each switched by the app's stream selection (`map`, `field`) and listed in
  the welcome's `layers`, with their state in the robot state's `layers`: the lidar map
  (`M_LM_NA_1`), FAST-LIO's `/cloud_registered` kept as 0.25 m voxels in `odom` (floor and
  ceiling left out, at most 12000 voxels within 40 m) and sent every 2 s in the map frame, so
  a new `map -> odom` moves it with the pose; cleared on `odometry/restarted`, not offered
  without FAST-LIO (`method: external`); and the field view (`M_FV_NA_1`), the JSON
  dharma_control's mux now publishes on `control/field_view` at 2 Hz while someone listens:
  the stop and limited zones of the current command and the safety scan's points marked by the
  zone they are in, plus the blind sectors. Under 100 KB/s over Wi-Fi with the live scan. The
  app's brief: docs/briefs/lidar-map-field.md.
- Narrow aisles (Lynx S10 Pro in a mall): dharma_control's protective field takes three
  read-only options, off by default: `field.arc_extension: straight` (the gap beyond a curved
  command's stop runs straight on, not into the side walls), `field.remote_creep_speed` (a REMOTE
  operator creeps closer to an obstacle) and `field.release_ramp` (after a cut or a stop the
  output grows back from the robot's estimated speed at its acceleration). `check_robot.py`
  refuses swept lanes inside the LiDAR self-filter band and a path shift closer than the follower
  guard.
- Docking at a charging point, for a robot whose own program docks it (the S10's auto-charge).
  The app's `mark_dock` stores the robot's map pose as the active site's charging point
  (`site/set_charging_point`, `<site>/charging_point.json`, in `site/status`); `dock_start`
  makes `docking_node` drive there with the normal navigation and its safety, turn in place to
  the point's heading, call `hooks.start_charge` (S10: `/s10/dock`) and then leave the robot
  alone, sending nothing, until the driver's `charge_state` reports `charging`; `dock_stop` calls
  `hooks.stop_charge` (S10: `/s10/undock`) and waits, again without a command, for `idle`, and
  is not refused for the e-stop (Dharma's e-stop does not stop the robot's program);
  `dock_cancel` stops going and aligning, never the robot's program. A robot without a charging
  command (the M20) is docked once aligned. `mark_dock` is refused while the robot is on or at
  the dock. `docking_node` `mode` `auto` (default) keeps the tag docking for a site that
  declares a dock tag. dharma_bridge offers the four commands while docking_node runs and
  reports `docking: {state, message, charging}` in the state. See docs/guide/Navigation.md
  (Docking at a charging point) and the Driver Contract.
- The robot driver contract, version 1: `docs/guide/Driver-Contract.md` (on the site under Guide)
  names the topics, services, behaviour and parameters every robot driver gives Dharma, the known
  drivers (l1w_ros2, s10_ros2, m20s_ros2), and that the vendor's navigation and remote are
  disabled while the hardware e-stop stays. New Robot and the README link it.
- `scripts/check_driver.py --namespace NS [--timeout S] [--no-motion-check]` checks a running
  driver against the contract: every required topic with its type and minimum rate, the
  diagnostics status `<ns>/driver` and its keys, the Trigger services, and `cmd_timeout` with one
  zero Twist (never a non-zero command). Prints a table, exits 0 or 1.
- dharma_bridge robot commands: `commands.robot_commands` of `bridge_node` (in the robot folder's
  `stack.yaml`, commented example in `robots/example/stack.yaml`) lists the driver's own Trigger
  services; the welcome sends them as `robot_commands` and the command `robot_command {name}`
  calls `<robot.driver.namespace>/<name>` for a listed name only, answering the service's
  `success` and `message`. A driver `emergency_stop` also requests Dharma's e-stop. The bringup
  and `check_robot.py` accept a `bridge_node` section in `stack.yaml`.
- dharma_bridge video and lidar: with `video.host`, `video.cameras` and `video.paths` the welcome
  tells the app where to play the cameras over WebRTC (MediaMTX); while the session asks for
  them the bridge sends JPEG camera frames from one `ffmpeg` (the app's fallback) and a lidar
  scan of `lidar.topic`. The README shows the Lynx S10 Pro values.
- dharma_bridge `remote_avoidance {on}`: the handheld switches REMOTE obstacle avoidance
  (`field.in_remote` of control_mux_node) for its session; the bridge restores the earlier value
  when the session ends.
- dharma_bridge sends the robot computer's load in `state.health` (`cpu`, `ram`, `ram_used`,
  `ram_total`, `temp`, and `gpu` on a Mali devfreq such as the S10 Pro's RK3588), the figures
  DharmaController reads and so far never got. It reads `/proc` and `/sys` itself every
  `telemetry.load_period_sec` (1 s; 0: off; set live) while a session is live, about 0.5 ms per
  read on the RK3588. `temp` is the hottest of the computer's own thermal zones, chosen by type
  (`telemetry.load_thermal_zones`: CPU, GPU, Tj, x86 package and the RK3588's sensors), never a
  Wi-Fi card's zone or a Jetson's PMIC-Die (a constant 100 °C).
- dharma_bridge stands down while the robot's own auto-charge runs: with
  `drive.charge_state_topic` (the driver's `charge_state`; empty by default, other robots
  unchanged) it drops the sticks, pauses navigation once, refuses `nav_start` and `nav_resume`,
  and reports the field `off` and the task as `charge` while the charge state is not `idle`; the
  handheld's `estop` then also calls the driver's `emergency_stop`, the one stop that reaches the
  robot. The driver contract says what a driver does meanwhile.
- dharma_bridge sites for the handheld, one site per mall: `list_sites`,
  `load_site {site, origin}` (`origin`: the robot was switched on at the site's start point and
  is localized there), `mapping_start {site, reset}`, `mapping_save`, `mapping_stop {save}`,
  `rename_site {site, to}` and `delete_site {site}` (moved into `<sites_dir>/.deleted/`,
  restored by hand). A site never changes while a route runs or is recorded, the robot docks
  (any phase `docking/status` names, on the dock too) or charges, a site is mapped or tags are
  recorded. `list_routes` and `route_info` read another site's routes, and after a site change
  `nav_start` and `nav_resume` wait for a route of the new site to be loaded (the follower keeps
  its route, also one from docking or the planner; the path loader's remember file,
  `commands.loaded_route_file`, names the loaded route). The state carries `site` and, while
  mapping, `mapping` with its scans and area. The guide's Mapping and Sites shows the app's way.
- Dock localization, for a robot whose own program docks it (the S10's auto-charge;
  dharma_localization `dock.enabled`, off by default): the robot resting on its charging pile
  (the driver's `charge_state` `charging`, the odometry still for `dock.settle_sec`) is the
  site's docked pose, `<site>/dock_pose.json`, kept by site_manager (`site/set_dock_pose`,
  `site/clear_dock_pose`, in `site/status`). It is recorded the first time the robot rests there
  localized from a tight, verified estimate (`dock.record_max_sigma_xy`), and every rest
  localizes or re-anchors the robot from it (source `dock`; a warning above `dock.warn_m`,
  refused above `dock.max_correction_m` unless the pose was carried over). With
  `assume_start_origin` a start on the pile localizes from it, or starts the map there
  (`dock_origin`) and records `0, 0, 0` when the site has none; a start away from the pile at a
  site with one stays `NONE` until it docks or gets a pose estimate. A short driver restart
  keeps the pose (`carried_over`, `dock.carry_max_gap_sec`). Charging by cable is the Driver
  Contract's new `charge_state` `line_charging`, never the pile (s10_ros2 reports it; an older
  s10_ros2 reports a cable as `charging`: see the Driver Contract). New: dharma_interfaces
  `SetDockPose` and the docked pose in `SiteStatus`; `localization/record_dock_pose`;
  dharma_bridge `record_dock_pose`, `clear_dock_pose`, the localization words `Dock`,
  `Dock origin` and `Carried over`, and `loc_msg`, localization's message. The guides'
  Localization (On the dock) and Mapping and Sites (The docked pose) say how.
- dharma_utils: `SENSOR_LATEST`, a best-effort QoS that keeps only the newest sample;
  `run(..., events=True)`, rclpy's events executor where rclpy has it (Jazzy; Foxy and Humble
  keep the single-threaded executor), overridden for every node of a process by
  `DHARMA_EVENTS_EXECUTOR` (`1` / `0`); `DharmaNode.TF_DYNAMIC = False` for a node that needs
  only `/tf_static`.
- dharma_bridge `delete_route {file}`: the handheld deletes a route of the active site, which
  moves to `<site>/routes/.deleted/` (restored by moving it back). The route being recorded,
  the loaded route and a route that the bridge's `load_route` may still be loading are refused;
  the bridge reads the loaded route from the path loader's remember file, which the new
  parameter `commands.loaded_route_file` names (`~/.dharma/last_route`).
- dharma_bridge `rename_route {file, to}`: the handheld renames a route of the active site
  (`renamed <file> to <new file>`, `data: {file}`); it never replaces a file, not even one made
  while it runs. The route being recorded, the loaded route (read from
  `commands.loaded_route_file`, as `delete_route` does) and a route that the bridge's
  `load_route` may still be loading keep their names.
- lidar_sector_node levels with the robot's IMU when the odometry's odom -> base is late,
  restarting or missing, instead of blocking every sector: the IMU of the robot profile
  (`robot.odometry.imu`, else the first of `robot.sensors.imus`), its sample stamped nearest
  the cloud, turned into the base by the URDF's mount, yaw left out. An IMU without orientation
  (livox_ros_driver2's `/livox/imu` sends the message default (0, 0, 0, 1)) or one that
  disagrees with its accelerometer is not used. TF still comes first; with neither, or with an
  obstacle memory on (a cloud leveled by the IMU has no odom pose), the scans are BLOCKED as
  before. New parameter `filter.imu_fallback` (true). On the S10 Pro the safety scan stays
  usable while FAST-LIO restarts or falls 0.5 s behind. dharma_perception's README, Leveling.

### Changed

- The follower never commands more than `speed.cruise` (and the robot's limits), whatever asks
  for more; a live change of `speed.cruise` moves the cap too.
- `backtrack.after_sec` may be as short as 2 s (5 s before): backing up follows the driven trail,
  the space the robot just left, guarded by the motion guard and the mux field on the rear.
- dharma_bridge: the busy rule's refusal during a tag recording reads
  `tags are being recorded: wait for the recording` (also for the new `record_tag`).
- Path shift slides out of the way at the slide speed: while an obstacle ahead limits the
  forward speed below the route's, the robot slides toward its committed offset at up to
  `path_shift.offset_rate` and goes on along the route at the limited speed, never faster than
  the controller drives along its line (holonomic: at most `lookahead` m/s). Before, the
  holonomic controller's carrot at that limited speed moved it sideways at a few cm/s as it came
  up to a person on the route (S10 sim: 0.17 m beside the route 3 s after a person stepped in
  1 m ahead, then a detour; now 0.5 m and past without one), and the legged S10 seemed unable to
  get around them (outdoor test 2026-12-09).
- `scripts/setup.sh` always skips the rosdep keys of the packages of `external.repos`
  (`livox_ros_driver2`, `fast_lio`), as CI and the dev image do. Before, it skipped them only
  while `src/external` was missing, so FAST_LIO checked out alone failed `check rosdep` and
  `install rosdep` on the `livox_ros_driver2` that its package.xml still declares.
- lidar_sector_node keeps up on a slow computer (S10 Pro, RK3588): it takes TF on a thread of its
  own (every scan was BLOCKED, "no roll/pitch of the base", once /tf fell behind the clouds), the
  obstacle memory finds its cells by one int64 key and the nearest and second-nearest range of a
  sector come without a sort: about a quarter less CPU, safety scans 0.2 s old at 10 Hz instead
  of 0.7 s at 7.5 Hz. `TfCache.edge_ages` parses with libyaml and localization's tag input skips
  the TF scan when it looks for no tag.
- Less CPU on a slow robot computer (S10 Pro, RK3588), second round. lidar_sector_node reads its
  clouds, the mux, the follower and the planner the safety scan, and the avoidance node the
  sector scan with a queue of one (`SENSOR_LATEST`): a node that falls behind takes the newest
  cloud or scan instead of working through older ones (queued clouds made the safety scans reach
  the mux 0.5 to 0.68 s old, and the field went STALE). TF listeners keep the newest 10 `/tf`
  messages (was 100); odometry_monitor_node listens to `/tf_static` only, and route_recorder_node
  takes `localization/pose` while it records instead of keeping a TF listener. The odometry
  monitor, health, the route recorder, the grid mapper and the avoidance node spin on the events
  executor on Jazzy (`DHARMA_EVENTS_EXECUTOR=0` turns it off). The bridge's camera `ffmpeg`
  decodes without the deblocking filter and scales with `fast_bilinear`: 42 % instead of 51 % of
  an A55 core per stream.
- Less CPU on a slow robot computer (S10 Pro, RK3588), third round: nodes let go of what they do
  not use while idle. The path follower drops its TF listener and `odom` 10 s after it last
  wanted the robot pose with no run, the planner its TF listener, the safety scan and its monitor
  10 s after the last goal; both take them again for a route, a start or a plan, which waits up
  to `pose_wait_sec` for the pose as before. Their multi-threaded executor
  (`compat.MultiThreadedExecutor`) skips a message of an input dropped meanwhile, as Jazzy does:
  on Foxy and Humble rclpy raised `InvalidHandle` there and the node exited. localization_node in
  mode `topic` looks up its own `odom -> base_link` without a TF listener and polls tags only
  while one is looked for. An idle follower sends `navigation/status` once a second (every tick
  during a run and for 1 s after a change or a request), and the follower and avoidance markers
  are built only for a subscriber. lidar_sector_node reads, self-filters and bins each cloud once
  (the same scans, bit for bit), odometry_monitor_node reads its odometry once when the
  estimator's and the robot's are one topic (the S10's `/s10/odom`), `DharmaNode` publishers
  carry no QoS event handlers (two per publisher on Jazzy, walked at every executor wake-up), and
  `run()` wakes an idle node once a second, not ten times.
- dharma_health: a protective field `STALE` stays an error on `state:control` but no longer
  lowers `speed_scale`. The mux acts on a stale scan by itself at once (AUTO stops, REMOTE stops
  with `field.in_remote` and creeps at `field.remote_degraded_speed` without it); health's 0 held
  the robot up to a second (one health period) after a blip of one scan. A field `BLIND` and the
  e-stop still ask for 0.
- lidar_sector_node is the only node that always takes the LiDAR cloud (the S10's 2.5 MB at
  10 Hz; grid_mapper_node still takes it while mapping, localization_node with
  `scan_match.enabled`). It republishes every cloud it reads, thinned to 4000 points with the
  cloud's frame and stamp (to within float rounding), on `perception/cloud_preview`
  (dharma_perception `preview.max_points`); dharma_bridge draws the app's lidar view from it
  (`lidar.topic` default, was empty; a scan has at most `preview.max_points` points), and
  dharma_health reads the LiDAR's rate and stamps there (new `sensors.relays`, which
  dharma_bringup derives) with the same `sensor:<lidar topic>` issues: a LiDAR without a
  publisher still reads `not published`, a rate too low names the relay. Measured with a
  synthetic cloud of the S10's size on a desktop (Core Ultra 9 285K): health 3.4 % of a core
  less, the bridge 3.2 to 3.7 % less while the app shows the lidar, the preview 0.11 ms per
  cloud; about three times that on the RK3588 (estimated). Robot folders that set `lidar.topic`
  of `bridge_node` to the LiDAR drop it.
- dharma_utils `xyz_cloud` (perception's preview, dharma_sim's cloud) hands the points to the
  PointCloud2 as an `array('B')`: the generated setter of Foxy and Humble checks every byte of
  any other value in Python, about ten times the preview's own cost (1.3 ms of a desktop core for
  4000 points, measured with Jazzy's `ROS_PYTHON_CHECK_FIELDS=1`, which runs the same check).
- dharma_bridge handles the handheld's STOP and sticks as they arrive: an ingress thread reads
  the socket instead of the 10 ms poll and takes every `estop` first, then the newest stick. A
  stop that calls a driver service (the driver's `emergency_stop`, and `estop` during the
  robot's own charge task) waits for the executor instead, and the sticks after it wait for its
  hold. After a STOP the sticks go out as zero until `control/status` shows the e-stop, the
  session ends or `estop_release` finds nothing engaged (no timeout). Datagrams leave marked DSCP
  EF, camera, lidar and route segments best effort. New `bridge_node` parameters
  `link.ingress_thread` (true; false reads on the timer as before, with Python's GIL switch
  interval) and `video.ffmpeg_cpus` (`ffmpeg`'s CPUs, for a bridge pinned to one core).
  docs/guide/Safety.md describes the handheld's STOP, what confirms it and the hold.

### Fixed

- The known-free turn check kept its turn margin from the footprint box only: unseen space a
  few cm beside a LiDAR guard capped a pivot at about 3 degrees. The margin is kept from the
  `robot.body.boxes` parts too (mux and follower alike).
- dharma_health: a tag out of view held health DEGRADED (speed 0.5 under `tf:*`). Its ended
  TF edge must drop out (an optional edge may end), but the stamp estimate (the sample's clock
  minus an age read a few ms later, the buffer's stamp rounded to 1 ms) seemed to move between
  samples by more than the 1e-6 s allowed, so the edge read as updating and was reported
  `front_camera_optical_frame->tag36h11:0 N s old, varying (system load?)`. A stamp now moves
  only by more than 0.02 s.
- dharma_localization (`dock.enabled`): the charging pile became the map origin of a site that
  only has a start point. Dharma started with the robot charging on a pile while such a site was
  loaded (mapped from its start point, a route taught, no docked pose) put the map at the pile
  (`dock_origin`) and recorded `0, 0, 0` as the site's docked pose, so its map and route no
  longer matched and a later start at the start point stayed `NONE`. Only a new site (nothing in
  `site/status` holds its frame: no map or mapping session, routes, surveyed tags or charging
  point) starts its map on the pile now. A site with a frame of its own but no docked pose stays
  `NONE` there, and so records nothing, until a pose estimate, a tag or `assume_origin` says
  where the robot is; the status says so. Not map = odom: odometry that starts with the stack
  (FAST-LIO on the S10) starts on the pile too, so it would give the same made-up pose. The pile
  is still only `charge_state` `charging`, and a site with a docked pose re-anchors on it as
  before. While `site/set_dock_pose` is not available, `dock.auto_record` asks again instead of
  giving up for the stay, so a new site's `0, 0, 0` is not lost to a slow site manager.
- dharma_bridge: a robot command sent by its own name (`{"name": "stand_up"}`, as
  DharmaController sends it) answered `unknown command`, so the app's stand, sit and gait buttons
  did nothing; a listed name now runs as `robot_command {name}`.
- The driver contract named the robot commands' list `teleop_udp_node.robot_commands`, a node
  that no longer exists: it is `bridge_node` `commands.robot_commands`.
- dharma_bringup gives odometry_monitor_node the driver's odom when `robot.odometry.topic` is
  empty, as health and localization already did. Without it the monitor reported "odometry lost",
  health made that an error with speed scale 0, and no command moved the robot (S10 Pro).
- dharma_utils `valid_name` took a name that ends in a newline (`lobby\n`) for a valid site or
  route name: its pattern ended in `$`, which also matches before a final newline. It ends in
  `\Z` now, so such a name is refused everywhere (the bridge's route commands took `"a\n.csv"`
  as a route).
- lidar_sector_node: every sector BLOCKED ("no roll/pitch of the base") for about half a second
  whenever FAST-LIO's pose came a little late, even with the S10 Pro standing still. The newest
  odom -> base was aged against the node's clock, which already holds the 0.13 to 0.2 s the
  S10's cloud takes to be read; it is aged against the cloud stamp now
  (`filter.tilt_max_age`: how far the transform may lie from the cloud). With an obstacle memory
  on it must also be that fresh by the clock, as before (the memory places the points with its
  pose).

## [0.4.0] - 2026-12-08

### Added

- Navigation: avoidance modes take parameters (`<mode>.*` on path_follower_node, from the mode's
  `Config` dataclass, as controllers and policies do), so a mode such as a local planner can be
  configured. `controller`, `avoidance_mode` and `policy` offer the registered names, plugins
  included, as choices: the RViz tuning panel and the console show a list, with one selector per
  parameter. dharma_utils `param(choices=...)` takes a function for that.
- CI keeps the built docs current. The job `docs-check` fails when the manual's generated tables
  differ from the code (`docs/manual/tools/reference.py --check`) or when a diagram export or a
  PDF in `docs/pdf` is older than its sources (`scripts/docs_fresh.py`, by git history: an export
  must be committed with or after its last source change). The job `docs-pdf` builds the manual
  and the paper with LaTeX, fails on an error or an undefined reference and uploads them as the
  artifact `docs-pdf`. Why: the tables, five diagram PDFs, two SVGs and both PDFs were stale.
- `make -C docs diagrams DRAWIO_DOCKER=1` exports the diagrams with the headless draw.io image
  instead of an installed draw.io; `make -C docs check` runs the checks of CI.
- An integration test of the whole stack: `src/robot_bringup/test/ros/test_sim_bringup.py`
  starts `sim.launch.py` headless and checks that every node runs and none exits, that the
  driver's and the estimator's odometry flow, that localization leaves `NONE` and TF has
  map -> odom -> base_link, that `perception/sector_scan` sees the simulated LiDAR, that
  `health/status` is not `ERROR`, and that `control_mux_node` publishes on the driver's cmd_vel.
  Every package was tested alone; a break between packages now fails CI too.
- `scripts/check.sh`: the checks of CI on what changed against `main` before a push. It runs
  pre-commit on the changed files, `scripts/test` when `scripts/` changed, and in the dev container
  `colcon build` and `colcon test` of the changed packages and their dependents (`--all` for every
  file and package, `--base`, `--distro`, `--domain-id`, `--no-build`). Why: CI failed on a
  multi-line docstring caught by a package's `test_style.py` and on prettier formatting, both
  checkable before the push. `scripts/changed_packages.py` maps changed paths to packages.
- `scripts/dev.sh exec <command>` runs one command in the dev container; the commands run inside
  get `ROS_DOMAIN_ID` when it is set, and a linked git worktree inside the hub (`.wt/<name>`) runs
  in its own folder of the mount instead of the hub's.
- `scripts/release.py X.Y.Z [--date] [--dry-run]`: a release in one command. It sets the version
  in every `package.xml`, `setup.py` and `__version__` of the stack, in `docs/authors.tex` and in
  the docs that name it, and moves `[Unreleased]` of the root and every package CHANGELOG to
  `[X.Y.Z] - date` under a new empty `[Unreleased]`. It refuses a version that is not greater and
  a CHANGELOG with nothing to release (`--allow-empty NAME`), and prints the commit and tag
  commands instead of running them. Why: a release was the same edits by hand in 14 places.

### Changed

- **BREAKING** A robot runs the Dharma stack as released, with one config folder of its own; the
  hub is no longer a GitHub template. The hub did three jobs (the stack, the dev tooling and the
  template a product started from), and every product copied the composition: its own bringup
  package, a copy of the stack in `src/dharma` and `scripts/update_stack.sh` to move it. Now a
  robot builds the hub at a release tag in its own workspace, keeps the vendor's packages
  (driver, LiDAR driver, URDF) in another, and has one config folder (`robot.yaml`,
  `bringup.yaml`, `stack.yaml`, `sim.yaml`, `sites/`) in the private repository dharma_robots.
  `ros2 launch dharma_bringup robot.launch.py config:=<folder>` and `sim.launch.py
config:=<folder>` take the folder (default `DHARMA_ROBOT_CONFIG`; `scripts/setup.sh install
service` writes it to `/etc/<service>/robot.env`). `robots/example` is the example folder,
  `scripts/new_robot.py <name> --namespace <ns>` writes a new one from it and
  `scripts/check_robot.py <folder>` checks one (exit 0 or 1; the CI of dharma_robots runs it).
  `src/robot_bringup`, `scripts/init_project.py` and `scripts/update_stack.sh` are removed.
  Migration: a product made from the template keeps working with its own copy; to move it, put
  its `config/*.yaml` into a folder of dharma_robots, build Dharma from a release tag, launch
  `dharma_bringup` with `config:=<folder>`, and drop its bringup package, its `src/dharma` copy
  and `update_stack.sh`. Docs: [New Robot](docs/guide/New-Robot.md) (was New Product from
  Template), README, Getting Started, Robot Profile, Simulation, the manual's development chapter.

- **BREAKING** `scripts/setup.sh install service` writes `dharma.service` (was
  `robot_bringup.service`): it runs `ros2 launch dharma_bringup robot.launch.py
config:=$DHARMA_ROBOT_CONFIG` after sourcing `VENDOR_SETUP` (the vendor workspace) and then the
  stack, both from `/etc/dharma/robot.env` as absolute paths. On a robot that has
  `robot_bringup.service`, the install disables it and starts the new `robot.env` from
  `/etc/robot_bringup/robot.env`. `check service` names a missing or relative folder and a
  `VENDOR_SETUP` that is not an existing absolute file.

- `scripts/check_robot.py` follows the robot launch: fields still to measure or name (no LiDAR,
  empty frames, the robot's limits) are listed as pending and fail only with `--strict`; more than
  one LiDAR, a bad namespace or an explicitly empty `cmd_vel_topic` are problems. The CI of
  dharma_robots runs its structural part (no ROS). `scripts/new_robot.py` always writes `sites/`.

- `scripts/changed_packages.py` and `scripts/check.sh` count a change under `robots/` as a change
  of `dharma_bringup`; the CI checks `robots/example` with `check_robot.py`, and the docs jobs no
  longer skip for a repository without docs.

- `experiments/common/stack.py` finds the packages in `$DHARMA_SRC` and the layer folders of
  `src/dharma` only, no longer in a flat `src/dharma` or next to the hub (the layouts of the
  separate repositories).
- Every package README lists the same fourteen parts of the stack in its Dharma section, in one
  order (control, bringup and bridge included).
- The nine package `docs/README.md` files (dharma_localization, dharma_mapping, dharma_odometry,
  dharma_navigation, dharma_perception, dharma_bridge, dharma_health, dharma_rviz, dharma_sim) are
  removed. They repeated the package README; what only they said (the code layout, where
  parameters are documented) is now in the package README, and the README headers no longer link
  them.
- The template's `config/sim.yaml` says that the estimator topics and frames on the simulator
  come from what it publishes for `config/robot.yaml`: dharma_bringup's `sim()` derives them, so
  a product with other estimator names no longer restates them there.

- `make -C docs reference` (`docs/manual/tools/reference.py`) finds the packages by their
  `package.xml` under `src/` (the default; `SRC` or `--src` names another folder) instead of a
  fixed list of folders in separate checkouts next to the hub, which the stack no longer has. The
  parameter and interface tables, the stale diagram exports and the manual and paper PDFs were
  rebuilt.
- **BREAKING** `robot.launch.py` no longer runs with the odometry unwatched. The template's
  `config/robot.yaml` marks `odometry.rate_hz`, `world_frame` and `body_frame` as required: with
  `method: external` (or any method without a preset) a rate of 0, an empty frame (`mode: bridge`)
  or no odometry topic (an empty `odometry.topic` falls back to the driver's `odom_topic`) stops
  the launch and names them. Before, a product that filled only the LiDAR ran with no
  odometry rate or staleness rule in health and no estimator frames for localization, and only a
  launch warning said so. `robot.odometry.watch: false` (new, default `true`) is the explicit
  opt-out: the launch logs it, and health reports the standing warning `odometry:unwatched` while
  it watches no odometry (no topic, or a rate of 0). `sim.launch.py` is unchanged: dharma_sim
  supplies the odometry. Migration: write the estimator's rate, frames and (unless it is the
  driver's) topic into `config/robot.yaml`, or set `watch: false`. Docs: Robot Profile
  (Unwatched odometry), Health, New Robot.
- The stack is in this repository: the 13 stack repositories (`dharma_utils`, `dharma_interfaces`,
  `dharma_odometry`, `dharma_localization`, `dharma_mapping`, `dharma_perception`,
  `dharma_navigation`, `dharma_health`, `dharma_bringup`, `dharma_console`, `dharma_bridge`,
  `dharma_rviz`, `dharma_sim`) were
  merged with their whole history into `src/dharma/<layer>/<package>`. Why: one change across
  packages needed one pull request per repository, each waiting for the other's CI, and a
  release was 14 version bumps and 14 tags. Now one pull request, one CI and one tag. The old
  repositories are archived (read-only). Their tags are kept as `dharma_<repo>/vX.Y.Z`; the
  branches that never reached main as `archive/dharma_<repo>/<branch>`.
- One folder per package: `src/dharma/navigation/dharma_navigation/` held the old repository
  with two packages, so the module path was `navigation/dharma_navigation/dharma_navigation/`
  `dharma_navigation/`. `dharma_navigation` and `dharma_control` are now
  `src/dharma/navigation/dharma_navigation` and `src/dharma/navigation/dharma_control`, each with
  its own README, CHANGELOG and LICENSE like every other package; the repository README is folded
  into the `dharma_navigation` README and the repository CHANGELOG is the `dharma_navigation` one.
- One lint configuration and one CI at the root; `tooling/`, `scripts/sync_tooling.sh` and the
  per-package copies are gone. CI builds and tests every package on Foxy, Humble and Jazzy and
  clones nothing, so the `DHARMA_TOKEN` secret and its job are gone.
- `dharma.repos` is gone and `scripts/setup.sh` has no `repos` component; `scripts/dev.sh import`
  imports `external.repos` only.
- A product made with `scripts/init_project.py` carries the stack in `src/dharma`;
  `scripts/update_stack.sh <tag>` moves it to another Dharma release.
- `scripts/setup.sh install` no longer imports `external.repos` or installs Livox-SDK2 by
  default; `install livox external` adds them. Without `src/external`, rosdep skips the
  `livox_ros_driver2` and `fast_lio` keys, as CI and the Dockerfile do.
- The template-only tests key on `scripts/init_project.py`, which a product does not have, so
  they no longer run in a product, where `init_project.py` renamed the package they named. A
  product's own `robot.yaml` is checked as it is: an empty LiDAR `topic` or `frame` passes only
  when the launch names it.
- The template names no vendor, so `robot.launch.py` on its defaults needs nothing of
  `src/external`. Its `config/robot.yaml` describes a `pointcloud2` LiDAR with an empty `topic`
  and `frame` (the product writes in what its driver publishes; empty, they stop the launch,
  naming them), no IMU, and `external` odometry with an empty `topic`, `world_frame` and
  `body_frame` (see the `robot.launch.py` odometry entry above for what stops the launch).
  Before, it described a Livox Mid-360 with FAST-LIO, which needs
  `livox_ros_driver2`, FAST_LIO and Livox-SDK2. A product with that robot writes the Livox and
  FAST-LIO values back in (the guide's Robot Profile page shows them).
- The template starts no camera or tag detector: its `config/bringup.yaml` sets
  `fiducials: false`, so `robot.launch.py` on its defaults needs no camera and no `apriltag_ros`.
  Before, it took dharma_bringup's default `fiducials:=true` and started `apriltag_throttle` and
  `aruco_detector_node`. A robot with a camera and tags sets `fiducials: true` there.
- The default install builds no vendor SDK or package: `scripts/provision.sh install` installs
  `tools` only and `scripts/setup.sh install` `tools repos rosdep build`. Livox-SDK2 is the opt-in
  component `livox`, and the packages of `external.repos` (livox_ros_driver2, FAST_LIO) the new
  opt-in component `external` of `scripts/setup.sh`; `repos` imports `dharma.repos` only. A robot
  with a Livox LiDAR or FAST-LIO runs `scripts/setup.sh install livox external build`.
- The tests check behaviour in the code and config, not the wording of a CHANGELOG, a README, a
  guide or the manual. Why: CI broke at the 0.3.0 release because tests read an empty
  `[Unreleased]`. Removed: `scripts/test/_changelog.py` and its test `test_changelog_newest.py`,
  `test_changelog_node_sections.py`, `test_guide_dock_tag.py`, `test_guide_fiducials.py`,
  `test_guide_safety.py`, `test_guide_simulation.py` and `test_remote_avoidance_docs.py`, and the
  doc checks of `test_robot_profile_guide.py` (now `test_robot_file.py`), `test_no_leg_kilo.py`,
  `test_brake_drive.py`, `test_brake_test.py` and `test_ci_dev_image.py`. The behaviour they
  stood for is tested in the packages; the removed `tag.frame` of `docking_node` is checked in
  the new `scripts/test/test_docking_tag.py`.
- `dharma_odometry` reads the odometry method registry once per process (per
  `AMENT_PREFIX_PATH`) instead of at every lookup.

### Fixed

- Bridge: a handshake that arrives after the live session went silent now reports that
  session's timeout. Before, the end was lost: no zero command was sent, the running commands
  were not reset and "session ended" was never logged.
- Parameter examples in the manual, the guide (Health) and the dharma_navigation README key their
  node sections `/**/<node>`, as the stack's files do, so they reach the node under any namespace.
- Manual and guide match the fiducial code: the ArUco detector's tag frames (an AprilTag gets the
  frame apriltag_ros gives it), its full family list, and that `fiducials_detector:=apriltag`
  publishes no site frames until the product sets the `apriltag` node's `tag.ids`, `tag.frames`
  and `tag.sizes` (the guide said it needs no declaration, and named tag 4). The perception node
  table names the one LiDAR input of any `input.type` instead of Livox by default.

- `scripts/test` no longer depends on what lies untracked in the checkout: `test_init_project.py`
  copies and `test_repository_table.py` reads the files git tracks (`scripts/test/tracked.py`;
  without git, a walk that skips `.wt`, `build*`, `install*` and `log*`). Before, a hub with
  worktrees under `.wt/` or `build-<distro>`/`install-<distro>` folders made them copy the
  build output and find the worktrees' READMEs. A test checks that such folders change nothing.
- `test_release.py`'s `test_empty_unreleased_needs_allow_empty` writes its own dharma_rviz
  CHANGELOG with an empty `[Unreleased]` instead of relying on the real one having no entry, so
  a dharma_rviz change no longer breaks it.
- The template's `config/stack.yaml` keys `control_mux_node` and `health_monitor_node`
  `/**/<node>`, so a copy of it that rcl reads directly reaches the nodes in any namespace; a
  bare name reached the root node only (the bringup rewrote it, other readers did not).
- `dharma_localization` logs a tag correction at INFO on change only (a start, another tag, or the
  same tag after 30 s) instead of every 0.5 s while the robot stands at a tag.
- `dharma_odometry`: `wait_still` no longer hangs on Foxy when a Jazzy node on the same
  `ROS_DOMAIN_ID` matches the gate's topics. It execs the estimator, or exits, without destroying
  its DDS entities, which blocked for good in Foxy's `destroy_node`.
- `dharma_odometry`: a start that `wait_still` refuses (exit 2) is no longer respawned forever, and
  the console takes the estimator nodes from the method registry instead of naming FAST-LIO.

## [0.3.0] - 2026-12-07

### Added

- The robot file describes the driver, the sensors and the odometry source: `config/robot.yaml`
  states today's robot under `robot.driver`, `robot.sensors` (one LiDAR and one IMU called `main`,
  each in its own section) and `robot.odometry` (FAST-LIO on `main`), and the start line lists the
  LiDAR and the described odometry method. The stack reads one LiDAR topic: a robot file that lists
  more than one stops the launch and says to merge the clouds into one topic on the robot side
  (driver or vendor). `robot.launch.py` derives the sensor, estimator and frame parameters and the
  driver topics from it (see Changed). The launch warns where it does not follow the file: a set
  `robot_ns` other than `robot.driver.namespace` and a set `odometry` argument other than
  `robot.odometry.method` (empty equals `external`; not compared in the simulator). The robot file
  names no packages to start (see Changed, 'Vendor packages').
  The guide's Robot Profile page documents the format; three example robots sit in the bringup's
  test data. The command type `cmd_vel_type` draws no warning: the mux publishes `Twist` or
  `TwistStamped` as the file says.
- `dharma_bringup` in `dharma.repos`, in the `system` layer: the composition of the stack as its
  own package, which the template's thin launch files will use next. The guide's repository table
  lists it, and the token step of the product guide says that a token made for selected
  repositories needs every new repository of `dharma.repos` added.
- A dead-code check in the `experiments` job: `experiments/test/test_dead_code.py` fails when a
  public `dharma_utils` name (the `__all__` of its subpackages) has no caller in the stack, the
  bringup, the experiments or the scripts. A check inside `dharma_utils` cannot see the other
  repositories. Only a file that imports the name from `dharma_utils` (or from a module that
  imported it from there) counts as a caller, so `node.get_logger()` is no caller of
  `log.get_logger`. `common/dead_code.py` lists the names kept on purpose (`ALLOWED`, each with
  its reader or tracked pull request) and the dead names that still wait for their removal from
  `dharma_utils` (`REMOVE`, T9); an entry that gains a caller or leaves `__all__` fails the check.
- Health watches the driver's battery: the bringup adds `<battery_topic>:0.5:0` (the resolved
  `robot.driver.battery_topic`, `/robot/battery` in the template; nothing when it is empty) to the
  health monitor's `sensors.topics` (unless the stack file lists that topic already), so a driver
  that does not publish its battery is a warning (`sensor:<battery_topic>`, full speed) instead of
  navigation's battery handling staying silent.
- `dharma_console` in `dharma.repos`: menuconfig for a product's site and env files from the
  nodes' typed parameters, and a live terminal monitor of the stack with a report file.
- Documentation site: `docs/site` builds the guide, the READMEs and the PDFs into a VitePress
  site (search, dark mode, sidebar, edit links to the Markdown) published to GitHub Pages by
  `.github/workflows/docs.yml`; the Markdown in the repository stays the one source. Products
  copy the kit and set their own `site.config.mjs` and home page.
- Time synchronisation: `scripts/timesync.sh` (also `scripts/setup.sh install timesync ptp`).
  chrony makes the system clock follow `TIME_SERVERS` and serves the robot's other computers
  (`TIME_ALLOW`); `ptp4l` as PTP master on the LiDAR's interface (`LIDAR_IP` / `PTP_IFACE`)
  makes a Mid-360 stamp with the same clock. `check` reports the offset and the PTP master.
  The robot's `config/stack.yaml` turns on health's `clock:ntp` check (off in `sim.yaml`).
  Troubleshooting has a time synchronisation section; Getting Started, Health and the README
  point to it, and the manual has it in the health chapter (section 10.3). Manual PDF rebuilt.
- Docking and charging: dharma_navigation's `docking_node` in the bringup (centre on the dock
  tag, walk in, sit, start charging, undock); `config/stack.yaml` has its hook placeholders for
  the robot driver, `config/sim.yaml` points them at dharma_sim's dock station, so
  `docking/dock` works on the simulator (mall_loop: `charging_dock` on the west wall).
- Bringup argument `fiducials_detector` (`apriltag` | `aruco`): ArUco markers through
  dharma_perception's `aruco_detector_node`, same TF frames.
- Manual: docking and charging (tag geometry, dock estimate, control law, states, the field
  clearance), the ArUco detector, the simulator's dock, the macOS dev container; reference
  tables regenerated (they also lacked the 0.2 guard and field parameters). Paper: docking in
  the architecture and the limitations, still 8 pages. PDFs rebuilt.
- `scripts/dev.sh doctor`: Docker, compose, memory, CPUs, architecture and GitHub access.
- Foxy support next to Humble and Jazzy: dev container (`dev-foxy`, ports 5903 / 6082 on
  localhost, `.devcontainer/foxy/`), `scripts/dev.sh --distro foxy`, `scripts/setup.sh` on
  Ubuntu 20.04 (distribution from `/opt/ros` or the Ubuntu release; loguru from pip there).
- CI: Foxy in the stack build matrix (frozen image: fresh ROS apt key, end-of-life rosdep
  data, loguru from pip); scripts and experiments jobs on Python 3.8.
- Bringup: a launch warning for `/**` parameters besides `robot.*` (Foxy applies a node's own
  section after `/**`).
- Experiments: E5, backing up after the inspection at a stop point that faces a wall (360° scan,
  `inspection.reverse_distance_m` 1 m; no back-up, free, a person behind); E1 also with
  `field.human_speed` 0 (the braking model alone).
- CI: the job `DHARMA_TOKEN` stops a run without the secret `DHARMA_TOKEN` in a few seconds,
  with the reason and a link, and the jobs that clone the private stack do not start. Before,
  they failed in `git clone` with an authentication error. `tooling/ci-package.yml` has the same
  job for the stack repositories that have a `deps.repos`. The guide (New Product from Template,
  section 2) and the README say what the token is, where it is stored and what a missing or a
  wrong one looks like; the README of a new product points there.
- CI: the job `dev-image` builds the Jazzy dev image from `docker/Dockerfile` and runs
  `scripts/dev.sh import`, `up`, `build` and `test` in it: the pinned set of `dharma.repos` and
  `external.repos` is built and the tests of the stack and the bringup run. Before, no job built
  the Dockerfile or the third-party code (this is how a FAST_LIO that did not compile on Jazzy
  got in), the hub ran the tests of the bringup only and `dev.sh` got a syntax check. The image
  layers are kept in the GitHub Actions cache (`.github/compose.ci.yaml`). The container starts
  without the VNC desktop (`VNC=0`), which would take CPU from the timed ROS tests. The test step
  is non-blocking, because some timed ROS tests of the stack still fail under the load of a CI
  runner. A push builds the pins of `dharma.repos`; on a pull request a stack branch of the same
  name replaces only a branch version, never a tag or a commit. The guide (New Product from
  Template) says what the job does in a product and how long it takes.

### Changed

- The template's `config/sim.yaml` is empty: `sim.launch.py` takes the simulated robot's stack
  parameters (PointCloud2 input, the health topics and rules, the dock station's docking values)
  from dharma_sim's `config/stack.yaml`, which dharma_bringup merges after the product's
  `config/stack.yaml` and before `config/sim.yaml` (dharma_bringup H6). A product keeps only what
  it changes on the simulator in `config/sim.yaml`. `test/ros/test_composition.py` checks the
  simulator's docking confirmation and the known sections against dharma_sim's file, and the
  guide, the READMEs and the manual name it.
- The guide follows the owner decision 'Vendor packages': the robot vendor's packages (robot
  driver, LiDAR driver, URDF/TF) live in their own workspace and are started outside the Dharma
  stack, which only consumes their topics. `docs/guide/Robot-Profile.md` has a Vendor packages
  section and no longer lists `launch` and `run` as fields of the robot file's `bringup` section:
  `bringup.launch` and `bringup.run` are dropped: a set one stops the launch, naming it
  (dharma_bringup #14). `docs/guide/New-Product-from-Template.md` says that `robot_driver` stays
  empty when the driver is started elsewhere.
- **Breaking:** the docs follow dharma_navigation #22: the dock is the active site's tag with
  `"role": "dock"` in its `tags.json`, and `tag.frame` is gone. `docs/guide/Navigation.md` and
  the manual's docking and perception chapters say that `docking/dock` is refused while the site
  declares not exactly one dock tag; `docs/guide/Mapping-and-Sites.md` shows the role in
  `tags.json` and says to give the dock tag of every existing site that role once. The manual's
  docking parameter table is generated again from dharma_navigation main: without `tag.frame`,
  with the neutral hook names (dharma_navigation #16) and `charge.confirm_timeout_sec` 0.
- `docs/guide/Robot-Profile.md` says that a node that commands motion (`control_mux_node`,
  `path_follower_node`, `docking_node`) started without the bringup refuses a missing measured
  field too (dharma_navigation #19), instead of claiming that it falls back to a placeholder.
  It names the nodes that still take the placeholder body, among them the safety scan
  `lidar_sector_node`, whose self-mask can hide a real obstacle on a smaller robot, and no longer
  says that the mux makes up for it.
- Docking by its neutral names (dharma_navigation #16): the template's `config/sim.yaml` sets
  `hooks.engage`, `hooks.start_charge`, `hooks.stop_charge` and `hooks.release` instead of
  `hooks.sit`, `hooks.charge` and `hooks.stand`, which now stop `docking_node` at start, and keeps
  `charge.confirm_timeout_sec: 30.0` since the package default is 0 (dharma_navigation #14).
  `config/bringup.yaml` turns docking on for the simulator (`sim: {docking: true}`), so the sim
  keeps docking once dharma_bringup turns it off by default. A test of the template rejects an old
  hook name in the shipped files, and one checks that simulator docking has a charging
  confirmation; the check that docking is on in the simulator runs in the template only, so a
  product may turn it off. The Navigation and Getting Started guides name the state
  ENGAGING, the new hooks and the optional charging confirmation. The product guide's migration
  section tells a product that docks to rename its hooks and to set `docking: true` in
  `config/bringup.yaml`. The simulator test reads the docking value as `sim.launch.py` resolves it
  (the `sim:` block, then the top-level key, then `dharma_bringup`'s default), so a product file
  without a `sim:` block still needs the charging confirmation while docking is on by default.
- The template's `config/stack.yaml` holds only what differs from the package defaults:
  `remote_sources`, `nodes.expected: [""]`, the docking section (`tag.frame`, `goal.distance` and
  the `hooks.*` placeholders) and, in `config/sim.yaml`, `initial_pose_hz: 0.0` are gone; a
  comment keeps that `goal.distance` is measured on the dock. A restated default hid a later
  change of the package default. `test_shipped_overrides_differ_from_the_defaults` fails on an
  entry equal to its package default (for `sim.yaml`, the value after `stack.yaml`); the
  simulator's `goal.distance` is kept on purpose.
- The template's bringup keeps only its configuration and two thin launch files:
  `launch/robot.launch.py` and `launch/sim.launch.py` call `robot('robot_bringup')` and
  `sim('robot_bringup')` of `dharma_bringup`, and `robot_bringup/stack.py`, `bringup.py`,
  `launch_utils.py` and their tests are gone, so a product no longer carries a copy of the
  composition that drifts from the stack. The new `config/bringup.yaml` holds the product's
  launch argument defaults (no `robot_ns`: the robot file carries the namespace), and the launch
  gains the arguments of `dharma_bringup` (`docking`, `fiducials_detector` now defaults to
  `aruco`). The new `test/ros/test_composition.py`
  checks against the built stack that the launch files are the thin ones, that every node the
  composition starts or configures is a node of its package (`dharma.console` entry points), that
  the shipped files configure only known nodes, and that `robot.launch.py` takes the robot file or
  names every field it does not set (so a product's measured `robot.yaml` passes it). The product
  guide has a migration section for products made before.
- **Breaking:** a product on the thin launch files gets `dharma_bringup`'s tag detector,
  `fiducials_detector` `aruco` instead of `apriltag_ros`. It detects only the tags a site declares,
  so a site whose `tags.json` lacks `id`, `family` and `size` for a tag loses tag localization and
  docking on that tag. The migration section of the product guide tells products to declare each
  site's tags or to set `fiducials_detector: apriltag` in `config/bringup.yaml`; the Localization
  and Navigation guides name the ArUco detector as the default.
- **Breaking:** the bringup takes the driver topics from `robot.driver` of the robot file: the
  control mux publishes `cmd_vel_topic`, navigation reads `battery_topic` and `odom_topic`, the
  odometry monitor's speed test `odom_topic`, health watches `battery_topic` (no entry when it is
  empty), and `robot_driver` starts with the described namespace, an empty one too (`namespace:=`,
  as in the tmux layout), so the driver never falls back to its own default namespace. The namespace
  may be empty and a topic absolute (`/cmd_vel`). The `robot_ns` argument (`ROBOT_NS`) now defaults
  to empty, meaning the robot file's namespace, instead of `robot`; a set value replaces it, with a
  warning when it differs, and every node (and the simulator) gets a robot file whose
  `robot.driver.namespace` is that value, so health's driver check watches the topics the mux
  publishes. An empty `cmd_vel_topic` stops the launch, since the control mux would publish
  `/cmd_vel` instead. An empty `odom_topic` or `battery_topic` means the driver has none: navigation
  subscribes the hidden topic `/_none/odom` or `/_none/battery`, which nothing publishes, instead of
  falling back to `/odom` or `/battery`. `scripts/provision.sh` writes `ROBOT_NS=` into a new
  service environment (an existing one with `ROBOT_NS=robot` keeps replacing the file's namespace),
  the tmux layouts leave it empty and take the driver namespace and topics from the robot file
  (`python3 -m robot_bringup.driver`) instead of building `/${ROBOT_NS}/...`, and
  `scripts/init_project.py --robot-ns` writes the namespace into the product's robot file. The
  template's values give the previous topics (`/robot/cmd_vel`, `/robot/odom`, `/robot/battery`).
- `robot.launch.py` derives package parameters from the robot file (`robot_bringup/wiring.py`):
  health watches the described LiDAR at half its rate and the estimator's odometry at 0.8 of its
  rate (the driver's `odom_topic` when `robot.odometry.topic` is empty; a WARNING names
  `robot.odometry.rate_hz` or `topic` when no odometry is watched), each with a `sensor:<topic>=0.5`
  rule; the estimator, `odometry_gate` and `odometry_monitor_node` get their LiDAR, IMU and odometry
  topics, `localization_node` the estimator frames, the leveling IMU and the scan-matching cloud,
  `grid_mapper_node` the cloud, and `lidar_sector_node` its LiDAR input. No IMU starts the estimator
  without the still gate and turns leveling and the tilt check off. The estimator preset of the
  odometry method (`dharma_odometry/config/presets/<method>.yaml`) sits under the robot file and
  reaches every node as `robot_params`, so `config/robot.yaml` no longer restates what FAST-LIO
  publishes. `config/stack.yaml` no longer sets health's `sensors.topics` and `degradation.rules`:
  `robot.launch.py` derives them. The tmux robot layout starts what `robot.launch.py` would:
  `python3 -m robot_bringup.tmux` resolves the robot file with the estimator preset, the merged
  parameter file with the derived parameters and the estimator of `robot.odometry.method` with its
  arguments (`ODOMETRY` is empty by default and means the file's method), and every pane starts with
  them; a robot file the launch refuses stops the panes with the same message. A stack or
  `params_file` entry for a derived parameter still wins, with a warning. A node section keyed
  `/**/<node>`, `/<node>` (as the namespaced presets write it) or `<node>` is one section of that
  node, so it is neither reported as a typo nor escapes that warning; the merged file keys it
  `/**/<node>`, so the section reaches its node whatever namespace a product pushes. On Foxy,
  whose rcl skips `/**/<node>`, the per-node copies of `dharma_utils` deliver it to the nodes
  started through `dharma_utils.ros.launch.parameters()`, the odometry gate `wait_still` among
  them (dharma_odometry #25). A process that reads the file outside `parameters()` is not
  covered on Foxy (dharma_bringup #12). For `mode: bridge` health also watches the estimator's
  TF edge `<world_frame>-><body_frame>` (`tf.edges`, united with the edges of the files).
  `dharma_health`'s own defaults are read whether its file keys them `health_monitor_node` or
  `/**/health_monitor_node`, so the package's re-key does not stop the launch.
- **Breaking:** `robot.launch.py` stops, naming the parameter, when the robot file does not fit
  the estimator preset (number of LiDARs, a missing IMU, a LiDAR type the preset is not tuned for
  without `odometry.params_file`) or lists no LiDAR or more than one: perception reads one LiDAR
  topic, so `lidars: [""]` no longer starts the robot launch. An odometry method other than
  `external` without a preset (`leg_kilo`, or a `dharma_odometry` install without
  `presets/<method>.yaml`) stops it too, naming the preset file, unless the robot file sets
  `robot.odometry.topic` (and for `mode: bridge` `world_frame` and `body_frame`): otherwise health
  would watch no odometry and localization get no estimator frames. A stack file or `params_file`
  without health's `sensors.topics` now watches only the described sensors instead of
  `dharma_health`'s default LiDAR and odometry topics, and one without `degradation.rules` keeps
  `dharma_health`'s rules without its sensor rules.
- **Breaking:** `robot.launch.py` starts the estimator that `robot.odometry.method` names; empty
  starts none (as `external`), and a robot file that does not set it starts `fast_lio` as before.
  The `odometry` argument (`ODOMETRY`) now defaults to empty and, when set, replaces the file's
  method with a warning. `scripts/provision.sh` writes `ODOMETRY=` into a new service
  environment; an existing one with `ODOMETRY=fast_lio` keeps overriding the robot file. Before,
  a robot file with `method: ""` and a PointCloud2 LiDAR stopped the launch with a FAST-LIO
  preset error. The values for today's robot equal the previous ones; `sim.launch.py` derives
  nothing.
- **Breaking:** the bringup checks the description in the robot file (`bringup.robot_description`)
  and stops the launch, naming the parameter, on a section of an unlisted sensor, an unknown
  sensor field, a LiDAR without `topic` or `frame`, `odometry.lidars` or `odometry.imu` naming an
  unlisted sensor, a section besides `/**` and `bringup` (node overrides belong in the stack
  file), and any parameter in `bringup` (dharma_bringup #14 and #15 dropped `launch`, `run` and
  `urdf`, the last ones it took). A robot file that launched before with node sections in it no
  longer does.
- `docs/guide/Safety.md` follows dharma_control (dharma_navigation #18): in REMOTE a sector
  without fresh data counts as blocked, so with one of several LiDARs dead the robot creeps only
  toward the sectors it sees, and a stale or fully blind scan allows turning in place only.
- `docs/guide/Safety.md` follows dharma_control (dharma_navigation #23 and #24): in REMOTE
  turning is limited toward sectors without data as well, and a stale or fully blind scan allows
  no motion at all, not even turning in place. It documents the per-robot switch
  `field.in_remote` (REMOTE obstacle avoidance, default true): off, for robots without rear
  coverage, REMOTE ignores the safety scan, the e-stop and the speed limits stay, and
  `diagnostics` shows a lasting WARN.
- `docs/guide/FAQ.md` and the manual follow the same change: the FAQ answer for a covered LiDAR
  no longer promises a creep speed in REMOTE, the manual's protective field section describes
  the turning limit, the no-motion rule and the runtime switch, `params_control.tex` is
  regenerated against dharma_navigation #24 (`field.in_remote` is live), and the safety case
  cites the tests of the no-motion rule and of the WARN.
- The template's `config/robot.yaml` has no value for the fields that must be measured
  (`base_height`, the footprint and the limits): it lists each in a comment marked `# measured`,
  so `robot.launch.py` with the template alone stops and names all eleven, instead of driving a
  real robot with the example robot's body and brakes. `sim.launch.py` without `robot_params:=`
  uses dharma_sim's simulated robot (its `config/robot.yaml`, every field measured), and the
  tmux simulator layout passes that file too. The Robot Profile guide says so, and its brake
  test starts from cautious values written by hand.
- The template's `config/robot.yaml` marks every field that must be measured on the robot
  (`base_height`, the footprint and the limits) with `# measured`, and points the three braking
  values to the brake test (`scripts/brake_test.py`). The Robot Profile guide has a "Required
  fields" section: which fields they are and how to get each.
- The bringup (`robot.launch.py`, `sim.launch.py`) does not launch while the robot file lacks
  one of those fields: the error names every missing one, so a robot nobody measured no longer
  drives with the placeholder body and brakes. An empty robot file now gets this error instead
  of `no robot.* parameters`. A node started without the bringup still takes the package
  default.
- `scripts/setup.sh` is split: `scripts/provision.sh` holds the components of the computer
  (`ros`, `tools`, `livox`, `service`, `timesync`, `ptp`) and reads no checkout, `setup.sh` keeps
  the workspace bootstrap (`repos`, `rosdep`, `build`) and the same commands for every component.
  The dev image installs the Livox SDK with `provision.sh`, so an edit of the workspace bootstrap
  no longer rebuilds the Livox and rosdep layers. `check` takes component names
  (`scripts/setup.sh check build`). `ROS_SETUP` names the ROS setup file sourced before rosdep and
  colcon (default `/opt/ros/$ROS_DISTRO/setup.bash`).
- The repository table exists once, in the guide (`docs/guide/README.md`), with the layer of each
  repository, the hub and `dharma_console`, which the guide's copy lacked; the README links to
  it.
- rosdep no longer skips `python3-loguru` (Dockerfile, CI, `tooling/ci-package.yml`,
  `scripts/setup.sh`): no `package.xml` declares it, so rosdep never looked for it. loguru stays
  an optional import of dharma_utils that these files install by hand.
- The per-package CI (`tooling/ci-package.yml`) skips only `fast_lio` in rosdep, the one vendor
  package that a stack manifest declares (dharma_odometry). `livox_ros_driver2` and `legkilo`
  are gone from the skip list: no package of the stack declares them, and Leg-KILO is dropped.
  Each repository picks the change up with `scripts/sync_tooling.sh`. The CI diagram
  (`docs/diagrams/ci.drawio` and its SVG) and the manual name the same skip key.
- Simulator bringup: `config/sim.yaml` sets `initial_pose_hz: 0` under `sim_robot_node`, so the
  simulator never sends its true pose as the initial pose. The stack localizes from the tag in
  view of the start pose of `mall_loop` (`patrol_start`, added by dharma_sim together with its
  default `initial_pose_hz: 0`), as on the robot; a localization fault no longer hides behind the
  true pose. Needs that dharma_sim release; with an older one, localization stays `NONE` until a
  2D Pose Estimate. `experiments/e2e/drive_route.py` now waits until localization is up from a
  tag, not from any source.
- The stack is checked out by layer: `dharma.repos` puts each repository in
  `src/dharma/<layer>/` (`core`, `estimation`, `perception`, `navigation`, `system`, `tools`)
  instead of eleven folders side by side. Move an existing workspace with
  `scripts/dev.sh import` after removing `src/dharma`, then rebuild.
- VS Code dev containers: one folder per distro (`.devcontainer/foxy/`, `humble/`, `jazzy/`).
  The Humble one moved out of `.devcontainer/devcontainer.json` and Jazzy is new, so VS Code
  asks which distro to open instead of taking Humble. `scripts/init_project.py` renames the
  three.
- Tidy-up: one-line docstrings; the experiment protocols moved to `experiments/README.md`,
  the usage lines of the tools and launch files are comments. No change in behaviour.
- Documentation as plain Markdown in the repository: the GitHub wiki pages moved to `docs/guide/`
  with relative links and the diagram SVGs, so they render on GitHub (also in a private
  repository); the MkDocs site, its Pages workflow and `make -C docs site` are removed.
- The technical manual and the paper are committed as PDFs in `docs/pdf/` (`make -C docs pdf`).
- Python 3.8: `from __future__ import annotations` everywhere, ruff `target-version = "py38"`
  (`tooling/`), no 3.9+ runtime features in the experiments and tools,
  `dharma_utils.math.default_rng` instead of `np.random.default_rng`.
- Experiments: avoidance policies get the robot profile (dharma_navigation main).
- Experiments rerun on dharma_navigation #11 and dharma_perception #12: the follower reads the
  mux state (armed handshake) and the measured twist, avoidance looks around the direction of
  travel; results, tables, figure and the paper's evaluation, abstract and conclusion updated;
  the README's findings table became "Findings and fixes" with before / after numbers.
- Experiments rerun on dharma_navigation #13 (swept-footprint guard, `pass_margin`, rejoin
  planner, corner-aware corridor, reactive defaults): the rig's follower gets the sector centres
  (`ScanInput.centres`) as `path_follower_node` builds it; E1, E3, E4, E5 rerun (E1 and E2
  reproduce their CSVs; E3 changed with the follower's laps); results, tables, figure, README
  findings and open items, and the paper's evaluation, abstract and conclusion updated.
- Docs: Foxy | Humble | Jazzy in the README, guide, manual, paper and CI diagram.

### Removed

- Leg-KILO, which dharma_odometry drops as an odometry method (dharma_odometry #26, owner
  decision 'drop Leg-KILO'). The hub no longer names Leg-KILO: the commented-out `legkilo` entry
  of `external.repos` is gone, the dev image (`docker/Dockerfile`) and the hub CI no longer skip
  the `legkilo` rosdep key, and the guide, the diagrams, the site, the manual and the paper's
  methods name FAST-LIO and an external estimator only. A robot that runs Leg-KILO starts it
  itself and uses `odometry:=external`.
- The `urdf` field of the robot file's `bringup` section, which no launch read: the robot model
  (URDF, `robot_description`, the sensor mounts) is the robot's or vendor's job, as the stack only
  receives LiDAR data (owner decision 'One LiDAR input'). `docs/guide/Robot-Profile.md` says so
  under Frames. dharma_bringup drops
  the field from its check of the robot file, so a `bringup.urdf` stops the launch, naming it
  (dharma_bringup #15).
- `experiments/e2e/sim_params.yaml`: it pinned the route loader to `/tmp/dharma_sim/sites`, which
  `sim.launch.py` already passes to localization, mapping, navigation and the simulator as one
  `sites_dir` (dharma_bringup #7). `e2e/run.sh` starts the launch without it and takes the
  directory it clears from `dharma_sim.utils.files.SITES_DIR` instead of restating it.
- The tmux layouts: `scripts/start_tmux.sh`, `scripts/tmux/` and their test. They started each
  package by hand and had drifted from the bringup (a driver form it rejects, the stack file not
  merged, perception and health without the stack file); `robot.launch.py` and `sim.launch.py`
  start the same stack. `init_project.py` no longer edits them. The dev container keeps tmux and
  its `tmux.conf`.

### Fixed

- The boot service starts with the launch defaults: the environment template of
  `scripts/provision.sh` (`/etc/<service>/robot.env`) no longer writes `ROBOT_NS`, `ODOMETRY`
  and `SITES_DIR` (before `ROBOT_NS=robot`, `ODOMETRY=fast_lio`, then empty, and
  `SITES_DIR=$HOME/sites`), only commented examples. A set variable wins
  over the launch default, so the service ignored the product's namespace and kept its maps in
  `~/sites` while a hand launch used `~/dharma/map`.
  `scripts/setup.sh check service` warns when an existing file still sets one of them (no
  automatic edit of `/etc`). `init_project.py` writes the namespace into the robot file's
  `robot.driver.namespace` only, no longer into `provision.sh` or `config/bringup.yaml`: the
  template's `config/bringup.yaml` sets no `robot_ns`, which would replace the robot file's
  namespace, so a product that edits `robot.driver.namespace` gets the topics it describes.
- `scripts/start_tmux.sh robot` keeps the camera throttle and the tag detector:
  `scripts/tmux/robot.yaml` starts perception with `fiducials:=true` instead of relying on
  `perception.launch.py`'s default, which dharma_perception #6 turns off. A test checks that
  every tmux layout that starts perception passes `fiducials`.
- The `experiments` job is green against the stack's `main` again. The rig builds the
  perception `Frame` by keyword (the ring field is gone), and the follower driver fills an empty
  `controller` from `robot.kinematics` as `path_follower_node` does. The dead-code check no longer
  allows the tag and `SITES_DIR` names that have callers now, lists `io.read_tags` (no caller
  since localization reads `read_site_tags`) for removal, and the bringup takes its list of
  measured fields from `dharma_utils.robot.MEASURED` instead of a copy.
- `scripts/setup.sh check` asks for a rebuild after any checkout moved: the build stamp records the
  commit of the hub and of every repository of `dharma.repos` and `external.repos`, not the hub's
  commit only, and `check` names the checkouts that changed.
- `scripts/sync_tooling.sh` without arguments finds the checkouts under `src/dharma/<layer>/`
  again; it searched one level too shallow and found no repository since the layered layout.
- Jazzy: FAST_LIO builds on a fresh clone. `external.repos` takes the DarmawanRobotics fork
  (upstream `ROS2` with C++17 from ROS 2 Iron on; Foxy and Humble keep C++14) at a pinned
  commit, and `scripts/dev.sh import` without vcstool accepts a commit as the version.
- Bringup: package launches see only their explicit arguments on Foxy too (no
  `GroupAction(forwarding=False)` there: the scope unsets the bringup's arguments).
- `test_init_project` registers the module before running it (dataclasses with postponed
  annotations).
- macOS dev container: `scripts/dev.sh build` and `test` failed on the bash 3.2 of macOS in an
  interactive terminal (an empty array under `set -u`); `dev.sh` imports the stack with plain
  git when vcstool is missing; the image builds with a host gid that the image already has
  (macOS gid 20, `dialout` in Ubuntu) and on Linux the container user gets the caller's uid /
  gid by default.
- `scripts/dev.sh test` tests the stack and the bringup and leaves out the third-party code of
  `src/external`: the lint failures of `livox_ros_driver2` made it red on a clean workspace.
  It deletes older result files first, so the result is that of the run. `--base-paths src`
  tests everything.
- `scripts/init_project.py`: a product with the names of the guide (`my_robot_bringup`) passes
  its first lint run. The rename pushed one docstring of `experiments/common/worlds.py` over the
  line limit (ruff `E501`), which `pre-commit` does not rewrite. The guide says what to do when a
  longer name does the same.
- A product can measure its braking limits: `brake_test.py` moved from `docs/manual/tools/` to
  `scripts/brake_test.py`. `scripts/init_project.py` deleted it with `docs/manual`, although
  `max_decel`, `max_yaw_accel` and `reaction_time` of the robot profile are measured with it.
  It is executable, its analysis has tests, and the README of a new product points to the
  procedure (guide, Robot Profile).
- `scripts/brake_test.py drive` no longer moves the robot without odometry. Before, it sent the
  test speed at once: with a wrong `--odom` topic the robot drove at speed and the CSV held no
  measurement, and Ctrl-C left without a zero command. Now it waits up to 2 s for the first
  Odometry and exits with an error without moving, stops with zeros when the Odometry goes stale
  for 0.25 s, and sends a zero, writes the CSV and shuts down on every way out, Ctrl-C included
  (rclpy no longer shuts the context down on Ctrl-C first).

## [0.2.0] - 2026-10-23

The hub of the stack and the template a robot product is generated from.

### Added

- `dharma.repos` (every Dharma repository) and `external.repos` (livox_ros_driver2, FAST-LIO,
  optional Leg-KILO).
- Dev containers for Humble and Jazzy (`docker/`, `compose.yaml`, `.devcontainer/`): XFCE over
  VNC / noVNC on localhost, Livox-SDK2, the rosdep keys of every package, pre-commit and ruff;
  separate build/install/log volumes per distro.
- `scripts/dev.sh` (up, shell, build, test, vnc, down, clean, import; `--distro`),
  `scripts/setup.sh` (check / install ros, tools, repos, livox, rosdep, build, service),
  `scripts/start_tmux.sh` (one window per subsystem from `scripts/tmux/*.yaml`),
  `scripts/init_project.py` (template -> product), `scripts/sync_tooling.sh`.
- `tooling/`: the canonical ruff, clang-format, editorconfig, prettier, pre-commit and
  per-repository CI files.
- `robot_bringup` placeholder package: the robot profile (`config/robot.yaml`), stack overrides
  (`config/stack.yaml`, `config/sim.yaml`), `robot.launch.py` (the whole stack, optional robot
  driver) and `sim.launch.py` (the same stack on dharma_sim
  ; the composition in one module
  (`stack.py`), every include in its own launch scope; the robot profile validated at launch;
  the started nodes handed to the health monitor.
- CI: pre-commit lint, script tests, the whole stack built on Humble and Jazzy with same-branch
  dependencies, robot_bringup tests.
- README, CONTRIBUTING, pull request template, docs index.
