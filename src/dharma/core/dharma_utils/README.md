<div align="center">

# dharma_utils

**The shared toolbox of the Dharma stack: math, typed configuration, the robot profile, one
safety model, logging, TF and node helpers.**

[![CI](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

</div>

---

Everything outside `dharma_utils.ros` and `dharma_utils.testing` is plain Python and numpy, so
the algorithms of every package are unit-tested without ROS. It runs on ROS 2 Foxy (Python 3.8),
Humble and Jazzy: modules start with `from __future__ import annotations` (configuration hints
such as `tuple[str, ...]` and `float | None` are resolved on 3.8 too), and rclpy / launch
differences go through `dharma_utils.ros.compat` and `dharma_utils.ros.launch`, never through
checks of `ROS_DISTRO`, with one exception: the Foxy rewrite of `/**/<node>` sections in
`ros.launch` (see [Defaults under a namespace](#defaults-under-a-namespace)), because rcl reads a
parameter file only when a node starts. It reads `ROS_DISTRO` and, when that is unset or empty
(a systemd unit or cron job that does not source `setup.bash`), falls back to the launch
features of the installed distro.

rclpy keeps four things to itself that the stack needs. They are taken in
`dharma_utils/ros/compat.py` and nowhere else:

| Helper                                        | What it takes from rclpy                                                                                                                                                  |
| --------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `compat.parameter_overrides(node)`            | the parameters a node was given at start (files, command line, constructor), declared or not. `DharmaNode` warns once about the ones it never declared (a typo in a file) |
| `compat.wrap_publish(publisher, wrap)`        | replaces `publish` on the publisher (Foxy's `create_publisher` takes no `publisher_class`). `DharmaNode` uses it to drop publications after `destroy_node()`              |
| `compat.stop_executor(executor, timeout_sec)` | the thread pool of a multi-threaded executor and its worker threads, to wait a bounded time for the running callbacks                                                     |
| `compat.MultiThreadedExecutor`                | its `_take_subscription`, overridden: a subscription destroyed after the wait gives no message, as on Jazzy, not an `InvalidHandle` that ends the node (Executors)        |

`test/ros/test_rclpy_internals.py` fails when an rclpy release moves one of them, and when a
module other than `compat.py` reads an underscore name it does not define itself.

## Modules

| Module    |                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                          |
| --------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `math`    | angles, quaternions (x, y, z, w), SE(3) 4x4 transforms, `Pose2D` (SE(2), compose with `@`), filters (`Ema`, `SlewLimiter`, `RateMeter`, `Cusum`), `clamp` (NaN-safe), chi-square gates, `default_rng` / `default_rngs` (numpy 1.14+)                                                                                                                                                                                                                                                                                                                                                                                                                                     |
| `config`  | configuration as frozen dataclasses: `param(default, doc=, unit=, min=, max=, choices=, live=)`, `nested(...)`, `build()` validates and raises `ConfigError`, `dotted()` writes nested parameters as dotted names                                                                                                                                                                                                                                                                                                                                                                                                                                                        |
| `robot`   | `RobotProfile`: kinematics, base height, footprint, motion limits, frames, sensor names, odometry source and driver topics, shared by every node as the `robot.*` parameters, read at start and read-only afterwards; `robot.sensors`: one section per LiDAR and IMU (see Robot description)                                                                                                                                                                                                                                                                                                                                                                             |
| `safety`  | one braking model `d = v t_r + v^2 / 2a`, speed and separation with a walking person (ISO/TS 15066: `protective_distance`, `separation_speed`), the exact swept footprint along any direction (`swept_clearance`) and around a rotation (`rotation_room`; `turn_room` with the profile's drift, front gap and creep over the sampled turn centres, `turn_rate` the turn-rate cut of the guard and the mux, with `robot.limits.turn_creep_fast_*` at each rate's own creep and ramp, `turn_fits` for planned turns, `backup_for_turn` the back-up a turn needs), `SectorScan` semantics (blocked sectors are obstacles), the known-free rule on `perception/safety_unseen` (`known_free_limit`, `unseen_turn_rate` its turn cap; `UnseenSpace` and `UnseenFeed` in `safety.unseen`) |
| `io`      | atomic writes with `.bak`, tolerant JSON reads, path guards against traversal, route CSV, site layout and fiducial files                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                 |
| `grid`    | grid geometry, distance and likelihood fields, correlative scan-to-map matching with covariance                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                          |
| `plugins` | `Registry`: named implementations of an interface, extensible through entry points                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                       |
| `log`     | structured logging (`log.info('scan', points=n)`, `throttle=`, `once=`, `event()`), colored console through loguru, rotated JSON lines files with `DHARMA_LOG_DIR`                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                       |
| `ros`     | `DharmaNode` (typed parameters with live validation, logger, TF on `/tf` also in a namespace, guarded timers, shutdown hooks), `run()`, QoS profiles, message conversions, validated PointCloud2, markers, diagnostics; `ros.compat` and `ros.launch` hide the Foxy / Humble / Jazzy differences                                                                                                                                                                                                                                                                                                                                                                         |
| `testing` | in-process node tests (`Spinner`, `Collector`, `wait_for`), `check_package` (module size, pure `core/`, no shadowed Node members) and `check_manifest` (imports against `package.xml`)                                                                                                                                                                                                                                                                                                                                                                                                                                                                                   |

## Robot description

Next to the body and the limits, `RobotProfile` describes the robot's sensors, where odometry
comes from and the driver's interface. Every node that calls `declare_robot()` gets these
`robot.*` parameters; all are read-only after start. Nothing in the stack reads them yet: the
bringup and the packages switch to them one by one.

In a node, `declare_robot()` declares the profile once (a second call returns the same value)
and `declare_sensors()` declares the section of every listed sensor:

```python
sensors = self.declare_sensors()  # robot.sensors.lidar.<name>.* and robot.sensors.imu.<name>.*
for name, lidar in sensors.lidars:
    ...
```

The defaults of the body (`robot.base_height`, `robot.footprint.*`) and of the limits
(`robot.limits.*`, the braking model included) are placeholders: nobody measured them on your
robot. A node that moves the robot should declare the profile with
`declare_robot(measured=True)`; no node of the stack does so yet (the command mux, the path
follower and docking in `dharma_navigation` are to follow). It raises `ConfigError` naming every
one of these fields that the robot parameters did not set, so an empty `robot.yaml` stops it at
start. A value equal to the default counts as set, so a `robot.yaml` that still carries the
example's placeholder values passes the check: keep the measured fields out of an example until
someone measures them. Nodes that only display, plan or map call
`declare_robot()` and run on the placeholders. Outside a node, `RobotProfile.given` holds the
fields the parameters set (`None` when the origin is unknown, for example a profile built in a
test or changed with `dataclasses.replace`), and `require_measured(profile)` returns the
missing `robot.*` names; a profile of unknown origin misses all of them.

```python
self.robot = self.declare_robot(measured=True)  # ConfigError: robot.limits.max_decel: not set; ...
```

`declare_sensors()` raises `ConfigError` naming the parameter for a section of a name that is not listed, an
unknown field or a missing `topic` / `frame`. A node that never calls it does not warn about the
sensor sections it is given (every node receives the robot file).

| Parameter                                                   | Default                      | Meaning                                                                   |
| ----------------------------------------------------------- | ---------------------------- | ------------------------------------------------------------------------- |
| `robot.body.boxes`                                          | `[]`                         | parts beyond the footprint box, six values each (see below)               |
| `robot.sensors.lidars`                                      | `[]`                         | LiDAR names, in order; the first is the default one                       |
| `robot.sensors.imus`                                        | `[]`                         | IMU names                                                                 |
| `robot.odometry.method`                                     | `""`                         | estimator preset the bringup starts; empty: none                          |
| `robot.odometry.params_file`                                | `""`                         | estimator file, `<package>/<path>` or absolute; empty: the preset's       |
| `robot.odometry.lidars`                                     | `[]`                         | LiDAR names the estimator reads (from `sensors.lidars`); first is primary |
| `robot.odometry.imu`                                        | `""`                         | IMU name the estimator reads (from `sensors.imus`); empty: no IMU         |
| `robot.odometry.mode`                                       | `bridge`                     | how odometry reaches localization: `bridge`, `tf` or `topic`              |
| `robot.odometry.topic`                                      | `""`                         | `nav_msgs/Odometry` of the source; empty: the driver's                    |
| `robot.odometry.rate_hz`                                    | `0.0`                        | nominal rate; 0: not watched                                              |
| `robot.odometry.watch`                                      | `true`                       | `false`: `robot.launch.py` takes rate, frames, topic empty; health warns  |
| `robot.odometry.world_frame`, `body_frame`                  | `""`                         | bridge: the estimator's own TF edge                                       |
| `robot.odometry.urdf_frame`                                 | `""`                         | URDF frame equal to the estimator body; empty: the frame of `imu`         |
| `robot.odometry.cloud_topic`                                | `""`                         | PointCloud2 for mapping and scan matching; empty: the first LiDAR         |
| `robot.driver.namespace`                                    | `robot`                      | namespace of the driver topics; may be empty                              |
| `robot.driver.cmd_vel_topic`, `odom_topic`, `battery_topic` | `cmd_vel`, `odom`, `battery` | relative: under the namespace; `/x`: as written; empty: none              |
| `robot.driver.cmd_vel_type`                                 | `twist`                      | `twist` or `twist_stamped`                                                |

`robot.body.boxes` describes rigid parts outside or above the footprint box (a LiDAR guard, a
bumper, a mast, an actuator beside a sensor), six floats per part: `x_min x_max y_min y_max`
in base_link and `z_min z_max` above the floor when standing. It is the one description of these
parts. dharma_perception masks them in its self filter and treats them as occluders of its
visibility model. `RobotProfile` hands its footprint their floor plane (`Footprint.parts`, four
values per part, set from the body and not a parameter), so every motion check keeps them clear
like the body (`Footprint.boxes()`, `Footprint.reach_radius`, the sweeps, turns and the
known-free rule of `dharma_utils.safety`). `RobotProfile.reach` is `robot.footprint` grown to
hold every part, the collision box a protective field or guard should use so that it reaches
the tip of a guard bar.

```yaml
robot:
  body:
    boxes: [0.44, 0.53, -0.07, 0.07, 0.30, 0.40] # front LiDAR guard
```

Each listed sensor has its own section. A LiDAR, `robot.sensors.lidar.<name>.`:

| Field             | Default       | Meaning                                                                      |
| ----------------- | ------------- | ---------------------------------------------------------------------------- |
| `topic`           | required      | the cloud topic, as the driver publishes it                                  |
| `type`            | `pointcloud2` | input adapter name                                                           |
| `frame`           | required      | TF frame of the points                                                       |
| `frame_policy`    | `check`       | `check`: another header frame is rejected; `override`: the header is ignored |
| `rate_hz`         | `10.0`        | nominal scan rate                                                            |
| `stamp`           | `header`      | `arrival`: the sensor clock is not synchronised                              |
| `required`        | `true`        | false: adds points, never blocks                                             |
| `lowest_beam_deg` | `0.0`         | lowest beam in the sensor frame (-90 to 0)                                   |

An IMU, `robot.sensors.imu.<name>.`: `topic` (required), `frame` (set: wins over the header),
`rate_hz` (0: not watched).

```yaml
robot:
  sensors:
    lidars: [front, rear]
    lidar:
      front: { topic: /front/points, frame: lidar_front }
      rear: { topic: /rear/points, frame: lidar_rear, required: false }
```

Rules: a name matches `^[a-z][a-z0-9_]*$`, is unique and is not a YAML boolean word (`on`, `no`,
...); `[""]` is the empty list; `odometry.lidars` and `odometry.imu` name described sensors; a
section of a name that is not listed, or an unknown field, is an error. Without ROS,
`robot.sensors.read(values)` builds the sections from flat parameter values (the bringup) and
`robot.sensors.known_names(values)` returns every valid `robot.*` name.

## QoS

`dharma_utils.ros` has one profile per kind of traffic:

| Profile         | QoS                                    | For                                                                                    |
| --------------- | -------------------------------------- | -------------------------------------------------------------------------------------- |
| `LATCHED`       | reliable, keep last 1, transient local | maps, status, configuration: a late subscriber gets the last value                     |
| `SENSOR`        | best effort, keep last 5, volatile     | high-rate sensor data, and every subscription that counts messages (health's rates)    |
| `SENSOR_LATEST` | best effort, keep last 1, volatile     | an input that is only worth its newest sample: point clouds and scans, slow to process |
| `COMMAND`       | reliable, keep last 1, volatile        | velocity commands, safety scans                                                        |
| `EVENTS`        | reliable, keep last 20, volatile       | events and requests: every message matters                                             |

A subscription with `SENSOR_LATEST` holds one message: a callback that falls behind (a cloud that
takes longer than the period, a busy executor) takes the newest message next instead of working
through older ones, so the node never answers late by a queue. `lidar_sector_node` reads its
LiDAR and depth clouds this way, the control mux, the path follower and the planner their
`perception/safety_scan`, and the avoidance node `perception/sector_scan`. A best-effort reader
matches every publisher (reliable, best effort, transient local), so the publishers keep their
profiles; a reliable reader never matches a best-effort publisher. Do not use it where a message
must not be lost (events, requests) or where messages are counted: a reader that keeps one
message counts too few while it falls behind.

## TF

`DharmaNode.tf` (a `TfCache`) listens on `/tf` and `/tf_static` through `GlobalTfListener`, also
for a node in a namespace. Both subscriptions share one mutually exclusive callback group of their
own and have no QoS event handlers. On Jazzy, any subscription with rclpy's default event handlers
makes a `MultiThreadedExecutor` wake 7,000 to 17,000 times a second once a publisher is matched
(about 200 without them, measured with four threads and a 50 Hz `/tf`): the executor thread then
holds the GIL and delays every other callback. `DharmaNode.create_subscription` therefore adds no
event handlers unless `event_callbacks` is given; a plain rclpy node spun by a multi-threaded
executor needs `event_callbacks=compat.no_event_handlers()` (`tf2_ros.TransformListener` has them).
`DharmaNode.create_publisher` does the same for publishers
(`compat.no_publisher_event_handlers()`): rclpy gives each publisher two handlers on Jazzy
(incompatible QoS and type), waitables that every wake-up of any executor walks. rclpy's own
`/parameter_events` publisher and the broadcasters of `tf_out` are created through it too; pass
`event_callbacks` to keep handlers you want.

`/tf` keeps the newest `TF_DEPTH` (10) messages: a listener that falls behind skips older
transforms instead of working through them (tf2 interpolates between the ones it keeps).
`/tf_static` stays reliable and transient local with `TF_STATIC_DEPTH` (100), so a node that
starts late still gets every static frame. Every listener deserializes and stores every `/tf`
message in Python, whether the node needs it or not (about 1 ms each on an RK3588). A node that
needs only the URDF sets `TF_DYNAMIC = False` (`odometry_monitor_node`): its `tf` subscribes
`/tf_static` only, and `tf.lookup()` of a moving frame finds nothing. `release_tf()` destroys the
listener and its buffer while a node has no use for them (the path follower and the planner when
idle); the next `tf` builds a new one, which finds nothing until the transforms arrive again.
`tf` and `release_tf()` share a lock: a lookup running on another thread finishes on the cache it
holds. A multi-threaded node that releases spins on `compat.MultiThreadedExecutor`, as `run()`
does: on Foxy and Humble rclpy's own raises `InvalidHandle` for a `/tf` message the wait found
just before the release (see Executors). A node needs no listener for a transform it broadcasts
itself: `tf_out.send()` returns the `TransformStamped` it sent, the node keeps it in a buffer of
its own (`set_transform` on `compat.tf_buffer(CACHE_SEC)`), and
`lookup_in(buffer, target, source, stamp, now)` looks it up as `tf.lookup()` does, raising tf2's
`TransformException` (localization in mode `topic`).

`tf.fresh(target, source, max_age)` returns the latest transform only when it is at most
`max_age` seconds old and stamped no more than `tf.FUTURE_TOLERANCE` (0.5 s) ahead of the node's
clock. A transform from a sensor clock that runs ahead, or any transform while `use_sim_time` is
set and `/clock` has not arrived yet, is refused and `tf.error` says it is in the future.

## Sites

A site lives in `<sites_dir>/<site>/`: `map.yaml` and `map.pgm`, `tags.json`, `routes/*.csv`
(`io.SiteLayout`). `io.SITES_DIR` (`~/dharma/map`) is the one default of the sites directory;
packages import it instead of writing their own.

`tags.json` is keyed by TF frame. Each entry declares the tag and, once it is surveyed, holds its
pose in the map:

```json
{
  "dock_7": {
    "name": "Charger",
    "id": 7,
    "family": "tag36h11",
    "size": 0.16,
    "role": "dock",
    "x": 3.0,
    "y": 1.5,
    "z": 0.4,
    "qx": 0.0,
    "qy": 0.0,
    "qz": 0.0,
    "qw": 1.0
  }
}
```

| Key                                   | Meaning                                                                                                                                                     |
| ------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `name`                                | the operator's label, unique in the site, 1-48 characters (optional: a tag without one goes by its frame)                                                   |
| `id`                                  | marker id within the family                                                                                                                                 |
| `family`                              | a neutral name: `tag16h5`, `tag25h9`, `tag36h10`, `tag36h11`, `aruco_<n>x<n>_<k>`, `aruco_original`, `aruco_mip_36h12`; the detector maps it to its library |
| `size`                                | edge of the black square, in m                                                                                                                              |
| `role`                                | empty, or `dock`                                                                                                                                            |
| `x`, `y`, `z`, `qx`, `qy`, `qz`, `qw` | pose in the map; all seven or none (not surveyed yet)                                                                                                       |

- `io.read_site_tags(path)` returns every entry as a `SiteTag` (undeclared fields: `id` -1,
  `family`, `role` and `name` empty, `size` 0; `pose` None when not surveyed) and the problems it
  found (unknown family or role, a bad name, a wrong type, a partial pose); a bad field is left
  undeclared.
- `io.write_tags(path, tags)` takes poses or `SiteTag`s and writes the given poses. Every key
  that is not a pose key stays, also for entries it was not given, so a writer of poses never
  erases a declaration. The previous file is kept as `tags.json.bak`.
- `io.write_site_tags(path, tags)` writes exactly the given `SiteTag`s, declarations and poses:
  an entry it is not given is removed, a pose left out is cleared, a key it does not know (a
  note by hand) stays with its entry. The site manager writes the operator's changes with it.
- `io.write_tag_poses(path, poses, held)` writes recorded poses in one read and one write, only
  for the tags the file still holds as `held` (the `SiteTag`s when the recording started) says:
  same frame, id, family and size. It returns the frames it left out (deleted, moved to another
  id or resized meanwhile), so a recording never writes an undeclared pose-only entry back, and
  raises `ValueError` for a file with problems. Localization saves its recordings with it.
- `io.locked(path)` holds an exclusive advisory lock (`flock`) on the directory of `path` while
  its block runs. The site manager and localization both rewrite a site's `tags.json`; each holds
  the lock from its read to its write, so neither undoes the other's change.
- `io.tag_catalog` holds the tags an operator declares by name (the app): AprilTag `tag36h11`
  only, ids 0..586, sizes 0.01..2.0 m. `declare`, `edit` and `delete` take `{frame: SiteTag}` and
  return a `TagChange` (the tags after it, the tag, a message) or raise `TagRefusedError` with
  one line for the operator; a new tag's frame is `tag_frame(id)`, `tag36h11:<id>`, the frame
  apriltag_ros gives a tag without a table. `declare` keeps a tag of the same name, id and size
  with its pose; `again` (the app's `replace`) declares it anew without a pose, also with the
  same id and size, so a tag that localizes the robot can be surveyed anew. A pose without a
  declaration under `tag36h11:<id>` (a file from before declarations) becomes the declared tag,
  its pose kept (`again`: cleared), also when it has a name or role; `undeclared(tag)` tells such
  an entry, and `edit` gives it a name or role but no id, size or family. A name may not be the
  frame of another tag (`tag36h11:9` for id 5, or another tag's frame); a tag without a name goes
  by its frame, also after its frame followed a new id. `facing_yaw(pose)` is the heading the
  printed tag faces (its z axis in the floor plane; lying flat, its x axis).

## Example

```python
from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.config import param
from dharma_utils.ros import DharmaNode, run


@dataclass(frozen=True)
class GreeterConfig:
    rate: float = param(1.0, min=0.1, max=50.0, unit='Hz', live=False)
    name: str = param('world', doc='who to greet')


class GreeterNode(DharmaNode):
    def __init__(self):
        super().__init__('greeter')
        self.config = self.declare_config(GreeterConfig)
        self.robot = self.declare_robot()
        self.every(1.0 / self.config.rate, self.tick)

    def tick(self):
        self.log.info('hello', name=self.config.name, robot=self.robot.name, throttle=5.0)


def main():
    run(GreeterNode)
```

`ros2 param set /greeter name dharma` applies live; `rate` is read-only after start; a value
outside its range is rejected with the reason.

On SIGINT / SIGTERM `run()` stops the executor first (no timer fires and nothing is taken any
more; running callbacks get 2 s to finish), then runs the shutdown hooks while ROS still works
(their last publications go out), then destroys the node. A signal only sets a flag while the
node spins, so a second Ctrl-C (terminal and launch) is absorbed; publications from other
threads after `destroy_node()` are dropped instead of raising `InvalidHandle`. The first signal
also arms an exit deadline (`run(..., exit_deadline_sec=8.0)`): a node still alive then (stuck in
a callback, a shutdown hook or a thread the interpreter waits for) prints the stack of every
thread to stderr and exits with 1, before ros2 launch would SIGKILL it without a trace.

The executor wakes at least once a second (`run.WAKE_UP_SEC`, 1.0) to see a stop signal: a node
with nothing due stops up to a second after it, and an idle node spins once a second instead of
ten times.

### Executors

`run(make)` spins one node on a `SingleThreadedExecutor`, `run(make, threads=4)` on a
`MultiThreadedExecutor`. `run(make, events=True)` uses rclpy's `EventsExecutor` where rclpy has
it (Jazzy, rclpy 7.1.4 and later): it dispatches callbacks from C++ instead of rebuilding a wait
set in Python at every wake-up, which about halves the CPU of a node that reacts to many small
messages (on an x86 PC with the inputs of an S10 Pro, the odometry monitor 4.4 instead of 9.1 %
of a core, health 1.7 instead of 3.4 %). Foxy and Humble fall back to the single-threaded
executor; a node with `threads > 1` keeps its multi-threaded executor. The node logs
`spinning on the events executor` at start. The environment variable `DHARMA_EVENTS_EXECUTOR`
decides for every node of a process tree: `0` (or `false`, `no`, `off`) turns it off for all,
`1` (`true`, `yes`, `on`) on for every single-threaded node; anything else leaves each node's
choice.

`odometry_monitor_node`, `health_monitor_node`, `route_recorder_node`, `grid_mapper_node` and
`obstacle_avoidance_node` ask for it. The control mux, the follower and the bridge do not: rclpy
marks the executor experimental, and the nodes that drive the robot stay on the executor every
distro tests. Use `compat.make_executor(threads, events=...)` in tests, and
`compat.stop_executor(executor, timeout_sec)` to stop any of them (the events executor's
`shutdown` is a C++ method without a Python signature).

With `threads > 1`, `run()` spins on `compat.MultiThreadedExecutor`, which
`compat.make_executor()` returns too: rclpy's, except for a subscription that one thread
destroys after the wait found it ready and before a worker takes its message (`release_tf()`,
an input a node drops while idle: the path follower, the planner). Jazzy skips that message.
rclpy on Foxy and Humble raises `InvalidHandle` in the worker, outside the handler's
`try`/`finally`: the callback group stays busy and the next `spin_once` raises the error, which
ends the node. `compat.MultiThreadedExecutor` skips it on every distro. It covers subscriptions
only: on Foxy and Humble a timer, client or service destroyed that way still raises. Tests that
spin a multi-threaded node use it too. `compat.InvalidHandle` is rclpy's exception on every
distro (`rclpy.handle` on Foxy).

## Launch files

A package launch file evaluates its arguments in an `OpaqueFunction` and leaves the rest to
`dharma_utils.ros.launch`, which behaves the same on Foxy, Humble and Jazzy. No launch file
parses a boolean or assembles the parameter list itself:

```python
from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

import dharma_utils.ros.launch as dl

NODE = 'greeter'
ARGUMENTS = ('robot_params', 'params_file', 'use_sim_time', 'greeting')


def launch_setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    defaults = os.path.join(get_package_share_directory('greeter'), 'config', 'greeter.yaml')
    files = [arg('robot_params'), arg('params_file')]
    extra = {'name': arg('greeting')}
    return [
        dl.node(
            package='greeter',
            executable=NODE,
            name=NODE,
            parameters=dl.parameters(
                NODE, defaults, files, extra, use_sim_time=arg('use_sim_time')
            ),
            respawn=True,
        )
    ]


def generate_launch_description():
    declared = [DeclareLaunchArgument(name, default_value='') for name in ARGUMENTS]
    return LaunchDescription([*declared, OpaqueFunction(function=launch_setup)])
```

| Helper                                                        |                                                                                                                                                                                                            |
| ------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `boolean(value, name)`                                        | `true`, `1`, `yes` and `on` are True; `false`, `0`, `no`, `off` and an empty argument are False; any case. Another word raises `ValueError` with the argument's name                                       |
| `sim_time(value)`                                             | `{'use_sim_time': bool}` for a set argument, `{}` for an empty one: then the parameter files decide                                                                                                        |
| `parameter_files(defaults, files)`                            | the defaults file, then the set files in order. Empty and repeated ones are skipped, `~` is expanded, a set file that does not exist raises `FileNotFoundError`                                            |
| `parameters(node, defaults, files, overrides, use_sim_time=)` | the `parameters` of a node: `parameter_files`, then the launch arguments, which win over every file (`node_overrides`). An override that is empty or None is dropped: the files keep their value           |
| `node_overrides(node, values)`                                | the entries that put `values` over the node's section of the defaults file, on Foxy too                                                                                                                    |
| `parameters(..., namespace=)`                                 | the same, for a node under `namespace` (`''` is the root): the launch arguments go under the node's full name. On Foxy each file with a `/**` or `/**/` section gets a copy for the node alone (see below) |
| `defaults_file(path, namespace)`                              | a file for several nodes; on Foxy a copy in which each `/**/<node>` section is named `/<namespace>/<node>` (see below)                                                                                     |
| `full_name(node, namespace)` / `node_namespace(context, ns)`  | `/<namespace>/<node>`; the namespace a node gets in the launch context: its own when absolute, else under the pushed one (`PushRosNamespace`)                                                              |
| `node(...)`                                                   | a `launch_ros` `Node`; `respawn` and `ros_arguments` are applied the way the distro can (Foxy cannot respawn)                                                                                              |
| `group(actions, scoped=, forwarding=)`                        | a `GroupAction`; `forwarding=False` where the distro supports it                                                                                                                                           |

### Defaults under a namespace

A package's defaults key each node section `/**/<node>`, so the same file reaches the node at
the root and under `/robot1`; a robot, site or product file may do the same. Humble and Jazzy
match such a section; Foxy matches only `/**` and the node's full name, so the section would
reach no node there. `parameters` makes it work on every distro, with no namespace to pass:

```python
parameters = dl.parameters(NODE, defaults, files, extra)
return [dl.node(package='greeter', executable=NODE, name=NODE, parameters=parameters)]
```

Which value a node gets does not follow the file order alone. From Galactic on, rcl keeps one
section per name across all the files (a later file's values laid over that section's) and
applies the sections in the order their names first appear. So a `/**/<node>` section that
follows `/**` in a robot file beats a later site file's `/**`, and inside one file a `/**`
written after the `/**/<node>` section beats it. The launch arguments win over every file.

On Foxy `parameters` hands the node, for each file with a `/**` or `/**/` section, a temporary
copy of its own keyed `/**`: the node's `/**` and `/**/<node>` values from this file and every
earlier one, resolved in that same order. Sections for other nodes are left out, sections that
carry a full name are kept. A parameter file given to one `Node` reaches only that node, so
`/**` in the copy means this node, at the root, under `PushRosNamespace` or with its own
`namespace`. The last copy rcl reads holds the values Humble and Jazzy give the node. The
entries are plain paths. A file without `/**` or `/**/` sections, every file when none has a
`/**/` section, and every file from Galactic on, is passed unchanged. A file that names the node
both as `/**/<node>` and by its full name (`/<namespace>/<node>`, the root without `namespace=`)
raises `ValueError`. One Foxy limit is left: rcl puts an exact full-name section, in any file,
over every `/**` section, so on Foxy a full-name section beats a `/**` or `/**/<node>` section
it would not beat from Galactic on; key sections `/**` or `/**/<node>` to get the same values
on every distro.

`defaults_file(path, namespace)` is for a launch that hands one file to several nodes: on Foxy it
writes a copy in which each `/**/<node>` section becomes `/<namespace>/<node>`; the order of the
sections and every value stay, `/**` and sections that already carry a full name are left alone,
and a full name that would appear twice raises `ValueError`.

## Build

```bash
cd Dharma                          # the hub workspace: the stack is in src/dharma
rosdep install --from-paths src --ignore-src -y
sudo apt install python3-loguru      # optional: colored console and compressed log rotation
                                     # (Foxy / Ubuntu 20.04: pip3 install loguru)
colcon build --packages-up-to dharma_utils
colcon test --packages-select dharma_utils
```

loguru is the one module rosdep cannot install: it has no rosdep key on Ubuntu 20.04, 22.04 or
24.04, so `package.xml` names it under `<export>` (see [Package checks](#package-checks)) and it
is installed by hand as shown above. It is optional: dharma_utils and its tests work without it.
CI installs it, so one test writes through the console and file sinks with loguru blocked.

## Package checks

Every package of the stack runs two checks in its `test/test_style.py`:

```python
from __future__ import annotations

from pathlib import Path

from dharma_utils.testing import check_manifest, check_package

ROOT = Path(__file__).resolve().parents[1]


def test_package_conventions():
    problems = check_package(ROOT)
    assert not problems, '\n'.join(problems)


def test_manifest_declares_what_is_imported():
    problems = check_manifest(ROOT)
    assert not problems, '\n'.join(problems)
```

`check_package(root)` reports files that are too long, ROS imports under `core/`, members that
shadow rclpy's `Node`, docstrings of more than one line and, when ruff targets Python 3.8, what
breaks on Foxy.

`check_manifest(root)` compares what the Python files under `root` import with what
`root/package.xml` declares, so that `rosdep install` brings everything the package needs. It
reports `<file>:<line> imports <module>: package.xml does not declare <key>`, by these rules:

- The standard library, the package itself and helper modules next to a test, a script or a
  launch file are not dependencies. `setup.py` is not read.
- A ROS package is declared under its own name: `from sensor_msgs.msg import LaserScan` needs
  `sensor_msgs`.
- A Python module is declared by its rosdep key:

  | Module   | rosdep key            |
  | -------- | --------------------- |
  | `cv2`    | `python3-opencv`      |
  | `numpy`  | `python3-numpy`       |
  | `pytest` | `python3-pytest`      |
  | `ruamel` | `python3-ruamel.yaml` |
  | `scipy`  | `python3-scipy`       |
  | `yaml`   | `python3-yaml`        |

  A module that is not in the table may be declared as `python3-<module>` (`serial` as
  `python3-serial`). Add a module to the table (`ROSDEP_KEYS` in
  `dharma_utils/testing/manifest.py`) when its key has another name.

- Files under `test/` may be covered by a `test_depend`; every other file needs a `depend` or an
  `exec_depend`. A dependency with a `condition` attribute counts as declared.
- An import inside `try: ... except ImportError:` is optional and needs no declaration, unless
  the handler ends in `raise`: then the code does not work without the module, and it is
  declared like any other.
- For the keys of the table, a declared key that nothing imports is reported as
  `package.xml declares <key>: nothing imports <module>`. `python3-pytest` is kept by every
  package that has a `test/` directory.
- A module that has no rosdep key is named under `<export>`, with the reason and how it gets
  installed. `rosdep install` does not bring it, so the package has to work without it: the
  entry covers only imports that are optional by the rule above. Any other import of the module
  is reported as
  `<file>:<line> imports <module>: an undeclared_import must be guarded by except ImportError`.
  An entry without a reason, or for a module that nothing imports, is reported too.

  ```xml
  <export>
    <build_type>ament_python</build_type>
    <undeclared_import module="loguru">rosdep has no key for it: pip3 install loguru</undeclared_import>
  </export>
  ```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one folder per part in the hub:
**utils** ·
[interfaces](../dharma_interfaces) ·
[odometry](../../estimation/dharma_odometry) ·
[localization](../../estimation/dharma_localization) ·
[perception](../../perception/dharma_perception) ·
[mapping](../../estimation/dharma_mapping) ·
[navigation](../../navigation/dharma_navigation) ·
[control](../../navigation/dharma_control) ·
[neupan](../../navigation/dharma_neupan) ·
[health](../../system/dharma_health) ·
[console](../../system/dharma_console) ·
[bringup](../../system/dharma_bringup) ·
[bridge](../../system/dharma_bridge) ·
[rviz](../../tools/dharma_rviz) ·
[sim](../../tools/dharma_sim).

A robot runs a Dharma release (a checkout of a hub tag) with its own config folder
and builds its nodes and launch files on these helpers. Releases follow SemVer, see
[CHANGELOG.md](CHANGELOG.md).

dharma_utils is released under the [Apache License 2.0](LICENSE).
