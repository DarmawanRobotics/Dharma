# Robot Profile

The robot profile is the one description of the robot that every Dharma node reads
(`dharma_utils.robot.RobotProfile`). The bringup passes it to every node from one file,
`robot.yaml` of the robot's config folder ([New Robot](New-Robot.md)). The numbers below are an example robot (the
simulated robot of dharma_sim), not values to copy:

```yaml
/**:
  ros__parameters:
    robot:
      name: robot # model, for logs
      kinematics: omni # omni: vx, vy, wz (legged, mecanum); diff: vx, wz (max_vy must be 0)
      base_height: 0.35 # measured: m, base_link above the floor when standing
      footprint: # m, base_link to the edges (x forward, y left), from the body outline
        front: 0.40 # measured
        rear: 0.40 # measured
        half_width: 0.28 # measured
      limits: # below what the driver accepts
        max_vx: 0.8 # measured: m/s
        max_vy: 0.4 # measured: m/s
        max_wz: 1.0 # measured: rad/s
        max_accel: 0.5 # measured: m/s^2
        max_decel: 0.6 # measured (brake test): m/s^2, braking
        max_yaw_accel: 1.5 # measured (brake test): rad/s^2
        reaction_time: 0.25 # measured (brake test): s, command to braking (sensing + transport)
      frames:
        map: map
        odom: odom
        base: base_link
```

The bringup validates it at launch (unknown names and out-of-range values stop the launch with
the reason) and every node validates it again; `ros2 param describe /<node> robot.limits.max_vx`
shows the unit and range. `max_vy` must be 0 for `diff` robots and the three frames must differ.

## Required fields

These fields describe the robot's body and brakes. Nobody can guess them for a robot, so they
must be measured on it:

| Field                                                                                | How to get it                                                              |
| ------------------------------------------------------------------------------------ | -------------------------------------------------------------------------- |
| `robot.base_height`                                                                  | `base_link` above the floor, standing                                      |
| `robot.footprint.front`, `robot.footprint.rear`, `robot.footprint.half_width`        | the body outline around `base_link`, with everything mounted on it         |
| `robot.limits.max_vx`, `robot.limits.max_vy`, `robot.limits.max_wz`                  | below what the driver accepts (`max_vy` is 0 for `diff`)                   |
| `robot.limits.max_accel`                                                             | what the robot reaches with full payload                                   |
| `robot.limits.max_decel`, `robot.limits.max_yaw_accel`, `robot.limits.reaction_time` | the brake test ([Measure the braking limits](#measure-the-braking-limits)) |

The example has no value for them: its `robots/example/robot.yaml` lists each one in a comment marked
`# measured`, to be measured and written in.

When one of them is missing from the robot file, the bringup does not launch (`robot.launch.py`,
and `sim.launch.py` with `robot_params:=`): it stops with an error that names every missing field,
so one launch lists all that is still to measure. The example's robot file
alone therefore does not launch. Without `robot_params:=`, `sim.launch.py` uses the
simulated robot of dharma_sim (its `config/robot.yaml`, every field measured for the simulated
body), so the simulator runs before the real robot is measured. Started without the bringup (its
package launch or `ros2 run`), a node that commands motion (`control_mux_node`,
`path_follower_node`, `docking_node`) does not start either: it stops with a `ConfigError` that
names every missing field. Every other node takes a placeholder body for a missing field
(`front` and `rear` 0.40 m, `half_width` 0.28 m). That includes the safety scan,
`lidar_sector_node` of dharma_perception: its self-mask and height band use `footprint` and
`base_height`, so on a robot smaller than the placeholder it drops real obstacles inside the
placeholder outline as robot body, and the mux gates on that scan. The planner, the route loader
and the avoidance take the placeholder too. Start these nodes through the bringup, or give them a
measured robot file. The other fields (`name`, `kinematics`, `frames`, the driver, the sensors
and the odometry source) are not required: a missing one takes its default.
`robot.body.boxes` (optional, empty) lists rigid parts beyond the footprint box, such as a LiDAR
guard or a bumper: six floats per part, `x_min x_max y_min y_max` in base_link and
`z_min z_max` above the floor. It is the one description of these parts. lidar_sector_node masks
them as the robot and lets them occlude its visibility model. Every motion check keeps their
floor plane (`x_min x_max y_min y_max`) clear like the body: the swept path of the motion guard
and the protective field, the turning room, the braking arcs, the known-free rule. So the field
reaches the tip of a guard bar instead of the edge of the rectangle. `RobotProfile.reach` (the
footprint grown to hold every part) is the collision box that reaches it too.

Two optional limits (0 by default) widen what every turn keeps clear (the motion guard, the mux field,
detours, rejoining): `robot.limits.turn_drift`, how far the body wanders while turning in place (a
legged robot steps; measure it as the largest odometry displacement of turns in place), on every side;
and `robot.limits.turn_front_clearance`, the gap kept ahead of the front edge all through a turn (the
larger of the two there). A point closer than that leaves no turn at all: the robot slides or waits.
It forces crabbing in aisles narrower than the turning circle plus twice the drift: with the
known-free rule (dharma_control `known_free.*`) the robot then turns toward the space it is to
enter instead of sliding into space it does not see (`holonomic.heading_follows_unseen`). Measure
the drift (S10: median 0.11 m, p90 0.22 m over turns in place); it applies to seen obstacles, the
known-free rule's own `known_free.turn_margin` to unseen space. With `known_free.turn_drift_rate`
above 0 (mux and follower alike) a turn whose drift would carry the body into unseen space goes at
that rate at most; at 0 the body may wander up to the drift into unseen space while turning.

A legged robot may also walk on while it turns in place: `robot.limits.turn_forward_left` and
`robot.limits.turn_forward_right` (m/s forward, per turn direction, 0 by default),
`robot.limits.turn_lateral_left` and `robot.limits.turn_lateral_right` (m/s sideways, + to the left)
and `robot.limits.turn_settle_time` (s, how long the forward creep goes on after the yaw stops). The
body then turns about the centre `(-vy, vx) / max(|wz|, 0.3 rad/s)` (a slower turn creeps further
per radian). The real creep is anything from none to that, and a turn that creeps less sweeps other
space (its rear and outer corners), so every turn check (guard, mux field, detour, rejoin, the
known-free rule) takes the least room over centres sampled from `base_link` to the full one, the
body grown ahead by `vx * turn_settle_time`. Such a body turns no slower than 0.3 rad/s, the slowest
rate measured: a turn without room at that rate is refused, and a cut turn is checked again at the
rate it is cut to. Measure both sides as the steady creep of pure turns from standstill (body frame,
LiDAR odometry: leg odometry under-reads it), at 0.3 to 1.0 rad/s, and take the smallest values
that cover the turns measured: a larger one refuses turns in aisles for nothing. The S10 creeps
0.075 m/s forward median (p90 0.16), right turns about 1.6 times more per radian than left ones,
drifting about 0.05 m/s to the left while turning right, for about 0.7 s after the yaw. The
follower's `make_room.*` (dharma_navigation) then backs up before a turn the body has no room for,
and with `make_room.pre_turn_distance` a little before any turn with something near (the legs swing
beyond the body); `make_room.enabled` switches both, live. Such a robot holds every motion on an
`EMERGENCY` (a turn would creep into it); `retreat.*` backs it away instead, translating only
(with the known-free rule on).

The creep may fall with the turn rate (a fast pivot shuffles less):
`robot.limits.turn_creep_fast_rate` (rad/s, 0 by default: off, every number as above) and
`robot.limits.turn_creep_fast_scale` (the forward creep at that rate and faster, a fraction of
`turn_forward_*`: linear from 1 at 0.3 rad/s, held above the fast rate; the sideways creep stays).
With it on a turn is checked at its own rate about its own, smaller circle, and the slow rates it
passes through are swept as they happen instead of with the room at 0.3 rad/s: the ramp-up and
the braking (`w / max_yaw_accel` each way) creep at up to the full `turn_forward_*` /
`turn_lateral_*` (the ramp-up from `base_link` or moved first, for a creep that lags the yaw; the
braking ahead and aside), then the settling creep goes on at the turn's own forward creep. A slow
turn needs at least the room it needed, a fast one a little more than its own circle: on the S10
(`max_yaw_accel` 1.6, fast rate 1.0, scale 0.6) a pivot at 1.0 rad/s needs a clear ring of 0.72 m
left / 0.76 m right for the creep alone (0.86 / 0.90 m with the drift and the front gap), against
0.71 / 0.75 m (0.85 / 0.89 m) at every rate before, and 0.74 / 0.78 m at 0.3 rad/s. Set
`max_yaw_accel` to the measured yaw braking: the ramp-up and braking creep grows with
`w / max_yaw_accel`. Planned turns (detour, rejoin, `make_room`) are checked at 0.3 rad/s.

Legged robots coast after a zero command (S10: 0.3-0.4 m) and the mux reads no odometry: set
`robot.limits.max_decel` and `robot.limits.reaction_time` so that the stopping distance covers the
measured coast at the speeds driven, and turn on the follower's `safety.check_measured`. With the
known-free rule on, add `perception/safety_unseen:5:0.5` to the health monitor's `sensors.topics`,
so a missing or old `safety_unseen` is a WARN on `health/status` (the app), not only on
`diagnostics`.

## What is derived from it

| Quantity             | Formula                                            | Used by                                                   |
| -------------------- | -------------------------------------------------- | --------------------------------------------------------- |
| inscribed radius     | `min(front, rear, half_width)`                     | planner lethal radius (+ margin)                          |
| circumscribed radius | `sqrt(max(front, rear)^2 + half_width^2)`          | oriented footprint checks, the ring swept when turning    |
| floor                | `base_link` minus `base_height`                    | height bands of perception and mapping, scan matching     |
| lateral speed        | `vy = 0` for `diff`                                | envelope, controllers, approach                           |
| stopping distance    | `D(v) = v * reaction_time + v^2 / (2 * max_decel)` | speed profile, path shift, motion guard, protective field |
| jump limits          | `max_vx`, `max_wz`                                 | odometry monitor, mapping jump gate                       |

With the example footprint the inscribed radius is 0.28 m and the circumscribed radius 0.49 m:
a planner that used one radius of 0.35 m (Dharma 0.1) could bring a corner of the body into a
wall in a narrow corridor.

## Measure the braking limits

`max_decel`, `max_yaw_accel` and `reaction_time` bound every speed limit in the stack. The
example has no value for them: measure them on the robot, in the worst case (slippery
floor, full payload, low battery), before it drives on its own. `scripts/brake_test.py` does
it. Run it from the Dharma workspace, with ROS sourced:

1. Open, flat area of at least three stopping distances; people kept away; hardware e-stop at
   hand; bringup running. The bringup needs every measured field, so write first, cautious
   values for the braking fields (a small `max_decel` and `max_yaw_accel`, a long
   `reaction_time`); the test replaces them.
2. Put the mux in REMOTE:
   `ros2 service call /control/set_mode dharma_interfaces/srv/SetMode "{mode: remote, source: dashboard}"`.
3. Record at least three runs per speed, up to `max_vx`, and the same for yaw up to `max_wz`:

   ```bash
   python3 scripts/brake_test.py drive --speed 0.5 --odom /<ns>/odom --out lin_0.5_1.csv
   python3 scripts/brake_test.py drive --axis angular --speed 1.0 --odom /<ns>/odom --out yaw_1.0_1.csv
   ```

   `drive` waits for the first message on `--odom` before it sends a speed: with no Odometry
   within 2 s (a wrong topic, for example) it exits with an error and the robot is not moved.
   Odometry that goes stale for 0.25 s during the run stops it with zeros and an error. On every
   way out, Ctrl-C included, it sends a zero command and writes the CSV.

4. `python3 scripts/brake_test.py analyze lin_*.csv` prints per run the speed before the step,
   the reaction time, the deceleration and the measured and modelled stopping distance, then
   the worst values. It needs numpy only, so it also runs on a laptop without ROS.
5. Set `max_decel` / `max_yaw_accel` to the smallest measured deceleration and `reaction_time`
   to the largest measured reaction **plus** the sensing delay the test does not see (the mean
   of `ros2 topic delay /perception/safety_scan` and one LiDAR frame period), then add margin.
6. Repeat the fastest runs with the new values: every measured stopping distance must stay
   below `D(v)`.

`scripts/brake_test.py demo` produces runs of the simulator's body model with known values, to
check the analysis. The manual (chapter 3) has the full procedure and an example.

## Sensors, odometry and driver

The same `robot:` block describes the robot's inputs: the driver's namespace and topics, the
LiDAR and every IMU by name, and where odometry comes from. The example's `robot.yaml`
names no vendor: a `pointcloud2` LiDAR whose `topic` and `frame` the robot writes in (empty,
they stop `robot.launch.py`, naming them), no IMU, and `external` odometry whose
`rate_hz`, `world_frame`, `body_frame` and `topic` (empty: the driver's `odom_topic`) the robot
writes in (empty, they stop `robot.launch.py`, naming them: see
[Unwatched odometry](#unwatched-odometry)). The example below is a robot with one Livox
Mid-360 and FAST-LIO, the driver under `/robot`; that robot needs Livox-SDK2 and the packages of
`external.repos` (`scripts/setup.sh install livox external build`, not in the default install):

```yaml
robot: # under /**: ros__parameters:, next to the profile above
  driver:
    namespace: robot
    cmd_vel_topic: cmd_vel
    cmd_vel_type: twist
    odom_topic: odom
    battery_topic: battery
  sensors:
    lidars: [main]
    lidar:
      main:
        topic: /livox/lidar
        type: livox_custom
        frame: livox_frame
        frame_policy: check
        rate_hz: 10.0
        stamp: header
        required: true
        lowest_beam_deg: -7.0
    imus: [main]
    imu:
      main: { topic: /livox/imu, frame: livox_imu_frame, rate_hz: 0.0 }
  odometry:
    method: fast_lio
    params_file: ""
    lidars: [main]
    imu: main
```

| Parameter                                             | Default                      | Meaning                                                                         |
| ----------------------------------------------------- | ---------------------------- | ------------------------------------------------------------------------------- |
| `driver.namespace`                                    | `robot`                      | namespace of the driver topics; may be empty                                    |
| `driver.cmd_vel_topic`, `odom_topic`, `battery_topic` | `cmd_vel`, `odom`, `battery` | relative: under the namespace; `/x`: as written; empty: none (not cmd_vel)      |
| `driver.cmd_vel_type`                                 | `twist`                      | `twist` or `twist_stamped`                                                      |
| `sensors.lidars`                                      | none                         | the LiDAR's name: exactly one on `robot.launch.py` (none or several stop it)    |
| `sensors.imus`                                        | none                         | names; no IMU: `[""]`                                                           |
| `sensors.lidar.<name>.topic`, `frame`                 | required                     | cloud topic as the driver publishes it, TF frame of the points                  |
| `sensors.lidar.<name>.type`                           | `pointcloud2`                | input adapter (`pointcloud2`, `livox_custom`, `laserscan`)                      |
| `sensors.lidar.<name>.frame_policy`                   | `check`                      | `check`: another header frame is rejected; `override`: the header is ignored    |
| `sensors.lidar.<name>.rate_hz`                        | `10.0`                       | nominal scan rate                                                               |
| `sensors.lidar.<name>.stamp`                          | `header`                     | `arrival`: the sensor clock is not synchronised                                 |
| `sensors.lidar.<name>.required`                       | `true`                       | not usable: every sector blocked; `false`: adds points, never blocks            |
| `sensors.lidar.<name>.lowest_beam_deg`                | `0.0`                        | lowest beam in the sensor frame, for the near-field memory                      |
| `sensors.imu.<name>.topic`, `frame`, `rate_hz`        | required, empty, `0.0`       | IMU topic, its frame (wins over the header), nominal rate (0: not watched)      |
| `odometry.method`, `params_file`                      | empty                        | estimator preset the bringup starts (empty: none), its file (empty: preset's)   |
| `odometry.lidars`, `imu`                              | none, empty                  | the listed sensors the estimator reads                                          |
| `odometry.mode`                                       | `bridge`                     | `bridge`, `tf` or `topic`: how odometry reaches localization                    |
| `odometry.topic`, `rate_hz`                           | empty, `0.0`                 | the source's `nav_msgs/Odometry` and its nominal rate (required, see below)     |
| `odometry.watch`                                      | `true`                       | `false`: run with the odometry fields empty (logged; health warns if unwatched) |
| `odometry.world_frame`, `body_frame`, `urdf_frame`    | empty                        | bridge: the estimator's TF edge, and the URDF frame equal to its body           |
| `odometry.cloud_topic`                                | empty                        | PointCloud2 for mapping and scan matching; empty: the LiDAR                     |

Rules the bringup checks at launch (each stops the launch and names the parameter):

- Names match `^[a-z][a-z0-9_]*$`, are unique and are not YAML boolean words (`on`, `yes`, ...).
- Every listed sensor has its section with `topic` (and `frame` for a LiDAR); a section of a
  name that is not listed, and an unknown field, are errors.
- `odometry.lidars` and `odometry.imu` name listed sensors.
- `sensors.lidars` names one LiDAR: the stack reads one cloud topic, so more than one stops the
  launch, and on `robot.launch.py` none stops it too (perception has no input without it).
  Merging several LiDARs into one topic (and publishing the robot model) is the robot's or
  vendor's job.
- The robot file holds the `/**` section only; node overrides go into the stack file.
- The `bringup` section takes no parameter: its `launch` and `run` lists are dropped (see
  [Vendor packages](#vendor-packages), dharma_bringup #14), and a `urdf` field stops the launch,
  which says it was dropped (dharma_bringup #15, see Frames). Any other parameter there stops the
  launch too.

`robot.launch.py` derives package parameters from the description and writes them into the
merged parameter file, below `config/stack.yaml` and `params_file` (a file that sets one of them
wins, and the launch warns naming it):

| From the description                                    | To                                                                                                        |
| ------------------------------------------------------- | --------------------------------------------------------------------------------------------------------- |
| the LiDAR's `topic`, `rate_hz`, `stamp`                 | health `sensors.topics` and `degradation.rules` (see [Health](Health.md))                                 |
| `odometry.topic`, `rate_hz`                             | the same, and `odometry_monitor_node` `odom_topic`                                                        |
| `odometry.world_frame`, `body_frame` (`mode: bridge`)   | `localization_node` `lio_odom_frame`, `lio_body_frame`; health `tf.edges` `"<world_frame>-><body_frame>"` |
| `odometry.urdf_frame`, else the frame of `odometry.imu` | `localization_node` `imu_frame`                                                                           |
| the IMU of `odometry.imu`                               | `odometry_gate` and `odometry_monitor_node` `imu_topic`, `leveling.imu_topic`, estimator                  |
| no IMU (`odometry.imu: ""`)                             | `wait_still:=false`, `leveling.enabled: false`, monitor `imu_topic: ""`                                   |
| the LiDAR of `odometry.lidars`                          | the estimator's cloud topic (FAST-LIO `common.lid_topic`)                                                 |
| `odometry.cloud_topic`, else a `pointcloud2` LiDAR      | `grid_mapper_node` `cloud_topic`, `localization_node` `scan_match.cloud_topic`                            |
| `odometry.params_file`                                  | the estimator's file argument (FAST-LIO `fast_lio_params_file`)                                           |
| the LiDAR                                               | `lidar_sector_node` `input.type`, its topic, `input.frame`, `memory.lower_fov_deg`                        |

lidar_sector_node reads the IMU of `odometry.imu` (else the first of `sensors.imus`) from the
description itself: it levels the clouds with it while odom -> base is late, restarting or
missing (dharma_perception's README, Leveling).

The odometry method is `robot.odometry.method`: empty starts no estimator (as `external`), and a
robot file that does not set it starts `fast_lio` as before. A set `odometry` argument (or
`ODOMETRY`) replaces it, with a warning. The estimator's preset,
`dharma_odometry/config/presets/<method>.yaml`, says what the
estimator publishes (`mode`, `topic`, `rate_hz`, `world_frame`, `body_frame`, `cloud_topic`) and
what it reads. The bringup puts it under the robot file (the robot file wins), passes the result
to every node as `robot_params`, and stops the launch when the description does not fit it: a
number of `odometry.lidars` other than the preset's, no IMU for an estimator that needs one, or
a LiDAR `type` other than the one the preset is tuned for while `odometry.params_file` is
empty. For an estimator without a preset (`external`, the robot's own estimator), write its
outputs in `robot.odometry` (see below). The robot file describes one LiDAR (see the rules
above). `sim.launch.py` derives nothing; the simulator has its own parameters.

### FAST-LIO with a LiDAR that is not a Livox

The `fast_lio` preset is tuned for a Livox Mid-360 (`input_type: livox_custom`): dharma_odometry's
`config/estimators/fast_lio.yaml` reads the Livox `CustomMsg` (FAST-LIO's
`preprocess.lidar_type` 1). Any other LiDAR is a `pointcloud2` LiDAR, and the robot gives FAST-LIO
a parameter file of its own in `odometry.params_file` (`'<package>/<path>'` or absolute; while it
is empty the launch stops, naming it) with the handler that reads the time of each point:
`lidar_type` 5 for RoboSense (a float64 absolute `timestamp` per point, as the rslidar driver
publishes it; the scan starts at its earliest point, so a cloud merged from several LiDARs works
too), 2 for Velodyne, 3 for Ouster, 4 for a Mid-360 that publishes PointCloud2. The point times
must be on the IMU's clock. The bringup writes the topics of `odometry.lidars` and `odometry.imu`
into FAST-LIO's `common.lid_topic` and `common.imu_topic`; the rest (the LiDAR-IMU extrinsic,
`blind`, `scan_line`) is the file's. Such a robot builds FAST_LIO without the Livox driver and
Livox-SDK2: `scripts/setup.sh install fast_lio build`.

The DEEP Robotics Lynx S10 is the example (`s10/robot.yaml` of dharma_robots). The vendor driver
merges its two RoboSense Airy into `/LIDAR/POINTS` (frame `lidar_link`, 10 Hz, about 91000 points
with the fields `x`, `y`, `z`, `intensity`, `ring` and `timestamp`, the header stamped with the
first point), the robot driver publishes the IMU as `/s10/imu` (200 Hz, the same clock), and the
FAST_LIO of `external.repos` ships `config/s10_airy.yaml` for them:

```yaml
robot: # under /**: ros__parameters:
  sensors:
    lidars: [main]
    lidar:
      main: { topic: /LIDAR/POINTS, type: pointcloud2, frame: lidar_link, rate_hz: 10.0 }
    imus: [main]
    imu:
      main: { topic: /s10/imu, frame: imu_link, rate_hz: 200.0 }
  odometry:
    method: fast_lio
    params_file: fast_lio/config/s10_airy.yaml
    lidars: [main]
    imu: main
```

On the S10's RK3588, FAST-LIO publishes `/Odometry` at 10 Hz on about a quarter of an A76 core.

### Unwatched odometry

Without a preset nothing but the robot file says what the estimator publishes. `robot.launch.py`
therefore stops, naming the fields, while there is no odometry topic (`odometry.topic` empty and
no `driver.odom_topic`, its fallback), `odometry.rate_hz` is 0 or, for `mode: bridge`,
`odometry.world_frame` or `odometry.body_frame` is empty. It does so for
`external` and for any other method without a preset (a method's `publishes` counts as
written; `rate_hz` is always the robot file's). The fields are required because with them empty
health has no rate or staleness rule for the odometry and localization gets no estimator frames:
the robot would drive with nothing watching its odometry.

A robot that must run that way says so: `odometry.watch: false` is the explicit opt-out.
`robot.launch.py` then starts and logs `WARNING robot.odometry.watch is false: the odometry runs
with ... empty` naming the empty fields. Health reports `odometry:unwatched` as a standing warning
while it watches no odometry: no topic or a rate of 0 ([Health](Health.md#unwatched-odometry)). `sim.launch.py` needs none of this: the simulated
robot of dharma_sim supplies the odometry.

Both launch files take the driver topics from `robot.driver`: the control mux publishes
`cmd_vel_topic`, navigation reads `battery_topic` and `odom_topic`, the odometry monitor
`odom_topic`, health watches `battery_topic`, and `robot_driver` is started with
`namespace:=<driver.namespace>`. The namespace lives in this file only: a set `robot_ns`
argument, `ROBOT_NS` or a `robot_ns` key in `bringup.yaml` replaces `driver.namespace`,
so the example's `bringup.yaml` and the service environment (`scripts/provision.sh`) set
none. Relative topics move with a replaced namespace, and every node and the simulator get a
robot file with that namespace, so nodes that read `robot.driver` (health's driver check) agree.
An empty `cmd_vel_topic` stops the launch. An empty `odom_topic` or `battery_topic` means none:
navigation subscribes the hidden topic `/_none/odom` or `/_none/battery`, which nothing
publishes, and health watches no battery. The launch warns at start where it does not follow
the file: when `robot_ns` differs from `driver.namespace`, and when a set `odometry` argument
differs from `odometry.method` (empty equals `external`).
`cmd_vel_type` draws no warning: the control mux publishes `cmd_vel` as `Twist` or
`TwistStamped`, as the file says.

Robots with two RoboSense Airy or three Livox Mid-360 (each merged into one topic by a node of
the robot) or one Ouster are described in `src/dharma/system/dharma_bringup/test/unit/data/`. The Livox driver
does not merge: with `multi_topic:=0` it puts every sensor's scans and IMU on the shared
`livox/lidar` and `livox/imu`, so the example runs it with `multi_topic:=1` (`livox/lidar_<ip>`,
`livox/imu_<ip>`) and merges the scans on the robot.

## Vendor packages

The robot vendor's packages (the robot driver, the LiDAR driver, the URDF and its TF) live in
their own workspace and are started outside the Dharma stack, for example by the vendor's own
launch or boot service. The stack only consumes their topics, as the robot file names them under
`robot.driver` and `robot.sensors`. The robot file therefore lists no packages to start:
`bringup.launch` and `bringup.run` are dropped (owner decision 'Vendor packages', 2026-12-07).
The bringup no longer reads them: a set one stops the launch, naming it (dharma_bringup #14),
even an empty list. Remove them from the robot file.

The optional `robot_driver` argument of `robot.launch.py` (`ROBOT_DRIVER`) stays for now: it
names a driver launch the bringup starts with the driver namespace; empty (the default) means the
driver is started elsewhere.

## Frames

`robot.frames` names the map, odom and base frames for every node. The LiDAR-inertial frames
(`camera_init`, `body`) and the sensor frames are written in `robot.odometry` and
`robot.sensors` (see above); until the bringup passes them on, localization and perception read
their own parameters. The sensor mounts come from the robot's URDF.

The robot model (the URDF, `robot_description` and the static transforms of the sensor mounts)
is the robot's or vendor's job: the driver or a vendor launch publishes it, and the robot file
names no URDF file. A `urdf` field in the `bringup` section was planned and is dropped by the
owner's decision that the stack only receives LiDAR data; `odometry.urdf_frame` still names a
frame of that model.
