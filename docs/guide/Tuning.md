# Tuning

Every Dharma parameter is typed: it has a description, a unit and a range, it is validated when
the node starts and on every `ros2 param set`, and an invalid value is rejected with the reason.
Safety values (limits, margins, timeouts) are **read-only at runtime**: change them in the
parameter file and restart.

```bash
ros2 param describe /path_follower_node speed.cruise      # description, unit, range, read-only
ros2 param set /path_follower_node speed.cruise 0.5
ros2 param dump /path_follower_node > follower.yaml
```

## The Tuning panel

In RViz (_Panels → Add New Panel → dharma_rviz/TuningPanel_): pick a node, **Load**, edit, then
**Apply** (_Apply on change_ is off by default; the mouse wheel changes a value only when the box
has focus). Ranges come from the node's descriptors, read-only parameters are disabled, and
`controller`, `avoidance_mode` and `policy` show only the section of the selected
implementation. **Save YAML** writes every shown value at full precision, ready for the
robot's `stack.yaml`.

## Where the values go

Parameters are applied in this order, later wins:

1. the package defaults (`config/<pkg>.yaml`, only what differs from the code);
2. the robot profile (`robot_params`, `robot.yaml` of the robot's config folder);
3. the robot's stack file (`stack.yaml` of its config folder, per node) and `params_file`;
4. non-empty launch arguments (an empty argument never overrides a file).

The bringup reports sections that match no node (typos), and every node reports parameters it
does not declare.

## What to tune first

| Order | What                     | Parameters                                                                                                                                                       |
| ----- | ------------------------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1     | the robot profile        | footprint, `base_height`, speed limits; **measure** `max_decel`, `max_yaw_accel`, `reaction_time` ([Robot Profile](Robot-Profile.md#measure-the-braking-limits)) |
| 2     | perception height band   | `lidar_sector_node`: `filter.height_min` / `height_max` (floor not seen, low obstacles seen), `filter.self_margin`                                               |
| 3     | protective field margins | `control_mux_node`: `field.margin`, `field.remote_margin`, `field.lateral_margin`, `field.yaw_margin`                                                            |
| 4     | follower speed           | `path_follower_node`: `speed.cruise`, `speed.approach_speed`, `speed.lateral_accel`                                                                              |
| 5     | passing obstacles        | `avoidance_mode` (a plugin mode: its `<mode>.*`); `path_shift.max_offset`, `path_shift.clearance`; or the avoidance node's `policy` and `shared.safe_distance`   |
| 6     | controller               | `controller` and its `<name>.*` section                                                                                                                          |
| 7     | localization noise       | `localization_node`: `estimator.sigma_xy_per_sqrt_m`, the yaw noise, `tag.max_distance_m`                                                                        |
| 8     | health                   | `health_monitor_node`: `sensors.topics`, `nodes.expected`, `degradation.rules`                                                                                   |

**Narrow aisles.** Lower the fixed gaps (`field.margin`, `field.remote_margin`, the follower's
`safety.*` margins, the planner's `costmap.margin`), not the braking limits or `human_speed`. Keep
each swept lane (`field.lateral_margin`, `safety.lateral_margin`) at least 1 cm beyond
`filter.self_margin`: `check_robot.py` refuses less, since a wall inside the self-filter band is
not seen. `field.margin` is also what covers the delay beyond `reaction_time` (a scan period, a
late scan) when a person walks toward the robot: at a closing speed of 0.9 m/s, 0.10 m covers
0.11 s. Measure the end-to-end delay before lowering it. A long measured delay needs a larger
`field.yaw_margin` for turns in place next to a wall, and a larger turn margin refuses a turn in
place in a tight aisle sooner. `field.arc_extension: straight` and `field.remote_creep_speed`
([dharma_control](../../src/dharma/navigation/dharma_control/README.md)) keep curved commands in
an aisle and an operator's slow approach from being limited more than needed;
`field.steer_straight` keeps a robot driving down a narrow corridor: a little steering is no longer held by the room to turn in place, and a turn that does not fit beside the walls becomes straight on while the lane ahead is clear.
`field.release_ramp` gives the speed back after a cut from the robot's estimated speed.
`field.pivot_min_rate` turns a legged robot that creeps while it turns in place fast enough to
stay in place when an operator's app sends slow turns (REMOTE only; the field checks the faster
turn).
`field.pivot_hold.enabled` keeps such a robot where a turn in place began (REMOTE and AUTO): the
mux translates it back from the odom -> base TF; start with `field.pivot_hold.gain` 1.0 and lower
it if the body rocks back and forth (late odometry).

Tune on the simulator first ([Simulation](Simulation.md)), then on the robot slowly, in an open
area, with someone at the e-stop. The manual lists every parameter of every node with its
default, unit and range.
