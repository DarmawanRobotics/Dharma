<div align="center">

# dharma_bringup

**The composition of the Dharma stack: one launch for every product.**

[![CI](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

</div>

---

A robot product keeps only its configuration and two thin launch files; this package starts the
stack for it.

[Product](#product) · [Arguments](#arguments) · [What the launch does](#what-the-launch-does) ·
[Build](#build)

## Product

A product package (for example the Dharma template's `robot_bringup`) holds its configuration
and calls `robot()` or `sim()` with its own name:

```python
# launch/robot.launch.py
from dharma_bringup.launch import robot


def generate_launch_description():
    return robot('my_robot_bringup')
```

```python
# launch/sim.launch.py
from dharma_bringup.launch import sim


def generate_launch_description():
    return sim('my_robot_bringup')
```

| File in the product's share | Read by           |                                                                                        |
| --------------------------- | ----------------- | -------------------------------------------------------------------------------------- |
| `config/robot.yaml`         | `robot`           | the robot profile, `/**: ros__parameters: robot: {...}` (unless `robot_params` is set) |
| `config/stack.yaml`         | `robot` and `sim` | per-node overrides of the package defaults for this robot                              |
| `config/sim.yaml`           | `sim`             | on top of `stack.yaml` and dharma_sim's `config/stack.yaml` (optional overrides)       |
| `config/bringup.yaml`       | `robot` and `sim` | the product's launch argument defaults (optional)                                      |

`config/bringup.yaml` holds the product's defaults of the launch arguments, for example its
namespace, and a `sim:` block that only `sim` reads (it overrides the simulator defaults of the
table below):

```yaml
robot_ns: acme
odometry: fast_lio
docking: true # the robot has a dock: off unless the product turns it on
fiducials: true # the robot reads tags: off unless the product turns it on
sim:
  site: mall_loop
  rviz: true
```

It is checked like the robot profile: a key that names no launch argument (in `sim:`, no argument
of `sim`) or a value of the wrong type stops the launch. `sim` takes the top-level keys it
declares too, except `site`, `sites_dir` and `fiducials`: there the simulator defaults win, so the
simulator never loads the real robot's site or writes its sites directory. Only the `sim:` block
changes those. Keyword arguments of the launch call change the declared defaults as well, for
example `robot('my_robot_bringup', log_level='debug')`; a keyword that names no argument of that
launch stops it with the list of arguments.

Precedence, first wins: the command line, a set environment variable (`robot` only; a variable
that is set but empty counts as unset), a keyword argument, `config/bringup.yaml`, the field
default of `Options`. The product's `package.xml` declares only
`<exec_depend>dharma_bringup</exec_depend>`: `dharma_bringup` declares the stack packages it starts.

| Module                           |                                                                              |
| -------------------------------- | ---------------------------------------------------------------------------- |
| `dharma_bringup/launch.py`       | `robot(package, **defaults)` and `sim(package, **defaults)`                  |
| `dharma_bringup/stack.py`        | `Options` and the composition: package launches, arguments, nodes they start |
| `dharma_bringup/bringup.py`      | argument validation, the robot file check, parameter file merging            |
| `dharma_bringup/launch_utils.py` | the launch actions shared by `robot()` and `sim()`                           |
| `dharma_bringup/product.py`      | the product's `config/bringup.yaml`: argument defaults, checked              |
| `dharma_bringup/driver.py`       | the driver namespace and topics of the robot file as the launch uses them    |
| `dharma_bringup/params.py`       | parameter file mappings: dotted names, merging, node section names           |
| `dharma_bringup/wiring.py`       | package parameters derived from the robot file and the estimator preset      |
| `dharma_bringup/testing.py`      | helpers for a product's tests: overrides that restate a package default      |

## Arguments

```bash
ros2 launch my_robot_bringup robot.launch.py                                   # the stack
ros2 launch my_robot_bringup robot.launch.py robot_driver:=my_driver site:=lobby
ros2 launch my_robot_bringup robot.launch.py site:=lobby start_mapping:=true   # map a new site
ros2 launch my_robot_bringup sim.launch.py rviz:=true scenario:=person_crossing
```

| Argument                       | Default (env)                                                        |                                                                                                                                             |
| ------------------------------ | -------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------- |
| `robot_params`                 | `config/robot.yaml`; `sim`: dharma_sim's `config/robot.yaml`         | robot file (profile, driver, sensors, odometry); `sim` without it runs on dharma_sim's simulated robot                                      |
| `params_file`                  |                                                                      | parameters on top of `config/stack.yaml`                                                                                                    |
| `use_sim_time` / `log_level`   | / `info`                                                             |                                                                                                                                             |
| `robot_ns`                     | (`ROBOT_NS`)                                                         | driver namespace; empty: `robot.driver.namespace` of the robot file. Set, it replaces that namespace (relative driver topics move with it)  |
| `stack_ns`                     | (`STACK_NS`)                                                         | namespace of every stack node and the simulator, `/<stack_ns>/<node>`; empty: the root. The driver keeps `robot_ns`                         |
| `robot_driver`                 | (`ROBOT_DRIVER`)                                                     | `<package>[/<file>.launch.py]` (default file `bringup.launch.py`), started with `namespace:=<driver namespace>`; empty: started elsewhere   |
| `odometry`                     | (`ODOMETRY`)                                                         | a method of dharma_odometry's registry (`fast_lio`, `external`, ...; `robot` only); empty: `robot.odometry.method` of the robot file        |
| `site` / `sites_dir`           | (`SITE`, `SITES_DIR`); `sim`: `mall_loop` / dharma_sim's `SITES_DIR` | empty: from the parameter files (or the last site); `sites_dir` reaches localization, mapping, navigation and the simulator as one argument |
| `start_mapping`                | `false`                                                              | map `site` from the start when it is new (odometry keeps its map)                                                                           |
| `fiducials`                    | `false`                                                              | camera throttle + tag detector; a product with tags turns it on in `config/bringup.yaml`, health then expects the detector                  |
| `fiducials_detector`           | `aruco`                                                              | `aruco`: dharma_perception `aruco_detector_node`, markers from `site/tags`; `apriltag`: apriltag_ros                                        |
| `camera_image` / `camera_info` |                                                                      | empty: the perception defaults                                                                                                              |
| `health`                       | `true`                                                               | start the health monitor                                                                                                                    |
| `docking`                      | `false`                                                              | navigation's `docking_node`; `false`: not started, and health does not expect it; another word: an error                                    |
| `world` / `scenario` / `rviz`  | / / `false`                                                          | `sim` only                                                                                                                                  |

The environment variables are read by `robot` only; `sim` ignores them. Each default and
description is defined once, as a field of `dharma_bringup.stack.Options`: the launch arguments
are generated from it. The defaults shown are those of `Options`; the product's
`config/bringup.yaml` changes them for that product.

## What the launch does

1. Validates every argument and the robot file: the profile (`dharma_utils.robot.RobotProfile`)
   with the driver, the sensors and the odometry source (unknown names and out-of-range values stop
   the launch with the reason). The robot file holds `/**` and an optional `bringup` section that
   takes no parameter: the former `urdf`, `launch` and `run` stop the launch, naming the field,
   since the vendor starts its packages (driver, LiDAR driver, robot model) itself, outside the
   stack. It describes exactly one LiDAR, since the stack reads one LiDAR topic (merge several on
   the robot side). A field that must be measured on the robot (`base_height`, the footprint and
   the limits, `dharma_utils.robot.MEASURED`) and is missing from the robot file stops the launch
   too; the error names every missing one. `sim` without `robot_params` reads dharma_sim's
   simulated robot, which sets them all, so the simulator runs before the product's robot is
   measured. A product package that is not built stops the launch with the command that builds it.
2. Merges the product's `config/stack.yaml` (in `sim` then dharma_sim's `config/stack.yaml`, the
   simulated robot's PointCloud2 input, health sensors and dock, the estimator names derived
   from the simulator's outputs (`launch.sim_estimator()`, see 4), and the product's
   `config/sim.yaml`) and `params_file` into one parameter file (later wins, parameter by
   parameter; a dotted name such as `goal.distance` and the same name nested under `goal:` are
   one parameter, written once, nested; a section keyed `/**/<node>` or `/<node>` counts as `<node>`, and the written file
   keys it `/**/<node>` so that it reaches the node under any namespace. Foxy's rcl skips
   `/**/<node>`: there a node reads it only through the per-node copy of
   `dharma_utils.ros.launch.parameters()` in its package launch. `wait_still` (node
   `odometry_gate`, at the root) gets such copies from `dharma_odometry`'s launch too), adds every
   started node to the health monitor's `nodes.expected` (names already listed there, e.g. the
   driver's, are kept) and the driver's battery `<battery topic>:0.5:0` to its `sensors.topics`
   (unless that topic is listed already; none when the robot file's `battery_topic` is empty), and
   reports sections that match no node (typos) and `/**` parameters besides `robot.*`: Foxy applies
   a node's own section after `/**` whatever the file order, so put overrides under the node name.
3. Includes each package launch (`dharma_odometry`, `dharma_localization`, `dharma_perception`,
   `dharma_mapping`, `dharma_navigation`, `dharma_control`, `dharma_health`) with
   `robot_params`, the merged `params_file` and only the arguments that are set. Each include runs
   in its own launch scope: no argument of this launch leaks into a package launch (Foxy has no
   `GroupAction(forwarding=False)`: the scope unsets this launch's arguments instead).
4. Runs each package launch (and in `sim` the simulator) under `stack_ns` when it is set
   (`PushRosNamespace` inside the include's scope): node names and relative topics move under it,
   the merged file's `/**/<node>` sections still reach the nodes, health expects
   `/<stack_ns>/<node>`, and on Foxy each package hands its nodes their sections under the full
   name (`dharma_utils.ros.launch.node_namespace()`). The robot driver is not pushed, and the
   odometry gate (`wait_still`, the estimator's launch prefix) stays at the root (on Foxy
   `dharma_odometry`'s launch hands it copies for `/odometry_gate`). In `sim` the simulator's
   relative estimator outputs and IMU are remapped to their absolute names, as a real robot
   publishes them. The bringup names none of them itself: `launch.sim_outputs()` asks dharma_sim
   (`dharma_sim.core.interfaces.interfaces()`) with the files the simulator node gets (its
   `config/sim.yaml`, the robot file, the merged stack file with the product's `sim.yaml`), so
   `robot.odometry.topic`, `cloud_topic` and the described IMU win, and a renamed simulator
   parameter (`imu_topic`, and in newer dharma_sim `lio_topic`, `lio_cloud_topic`) is followed.
   From the same answer the stack nodes get the estimator names (`odometry_monitor_node`
   `odom_topic` and `imu_topic`, `localization_node` `lio_odom_frame`, `lio_body_frame`,
   `imu_frame`, `leveling.imu_topic`, `scan_match.cloud_topic`, `grid_mapper_node`
   `cloud_topic`, `lidar_sector_node` `input.pointcloud_topic`), the topics absolute, so a
   product's `sim.yaml` restates none of them; a value it sets still wins.
   Health's `sensors.topics` entries for those outputs (dharma_sim's `config/stack.yaml` names
   them relative) are written absolute too, so health watches the topics where the simulator
   publishes them. dharma_rviz's layout is relative, so RViz shows the
   namespaced stack and its tools reach it; its robot topics (`stack.RVIZ_ROBOT_TOPICS`:
   `robot_description`, the camera image) are remapped to the root. The namespace separates node
   names and relative topics only: `/tf`, the frames and absolute sensor and estimator topics
   stay shared, so two robots on one network still need separate `ROS_DOMAIN_ID`s.
5. Takes the driver's namespace and topics from `robot.driver` of the robot file: relative topics
   sit under the namespace (`robot_ns`, when set, replaces it, also in the robot file the nodes
   and the simulator read), absolute ones stay as written. The control mux gets the command topic
   (the only publisher; an empty `cmd_vel_topic` stops the launch); navigation reads the battery
   and odometry topics, the odometry monitor the odometry topic. A driver without odometry or
   battery (an empty topic) gives navigation `/_none/odom` or `/_none/battery`, which nothing
   publishes, and health watches no battery.

6. Derives the package parameters from the robot file (`robot` only; `sim` keeps dharma_sim's
   `config/stack.yaml` and the product's `config/sim.yaml`). It loads the preset of the estimator
   that `robot.odometry.method` names (or the `odometry` argument), the file the method's
   descriptor names (dharma_odometry's method registry; FAST-LIO:
   `dharma_odometry/config/presets/fast_lio.yaml`), puts its `/**` values under the robot file (the
   robot file wins; a method without a preset puts its descriptor's `publishes` there instead) and passes that file as `robot_params`, so every node reads what the estimator
   publishes. The derived parameters sit below the stack file and
   `params_file`, the preset's node sections below those: a file that sets a derived parameter
   wins, and the launch warns with its name. Health's `sensors.topics` and `degradation.rules` are
   united with the product's lists by topic or rule pattern (the product's entry wins); a stack
   file without `degradation.rules` keeps the package's rules without its sensor rules. The launch
   stops when the description does not fit the preset (another number of `odometry.lidars`, no IMU
   for a preset that needs one, a LiDAR `type` other than the preset's while `odometry.params_file`
   is empty), when the robot file lists no LiDAR or one of a `type` perception does not read
   (`pointcloud2`, `livox_custom`, `laserscan`), and for a method without a preset (`external`
   included) unless the robot file (or the method's `publishes`) writes `rate_hz` above 0, for
   `mode: bridge` `world_frame` and `body_frame`, and an odometry topic (`robot.odometry.topic`,
   empty: the driver's `odom_topic`), naming the empty ones. `robot.odometry.watch: false` is the
   explicit opt-out: the launch then starts with a WARNING, and health reports
   `odometry:unwatched` while no topic or rate is left. `sim` checks none of it (the simulator is the
   odometry).

   | From the robot file                                     | To                                                                                                                      |
   | ------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------- |
   | the LiDAR's `topic`, `rate_hz`, `stamp`                 | health `"<topic>:<rate/2>"` (`:0` for `stamp: arrival`), `sensor:<topic>=0.5`                                           |
   | `odometry.topic` (empty: the driver's), `rate_hz`       | health `"<topic>:<0.8*rate>"` and its rule, `odometry_monitor_node.odom_topic`; rate 0: a WARNING                       |
   | `world_frame`, `body_frame` (`mode: bridge`)            | `localization_node` `lio_odom_frame`, `lio_body_frame`; health `tf.edges` `<world>-><body>`                             |
   | `urdf_frame`, else the IMU's frame                      | `localization_node.imu_frame`                                                                                           |
   | the IMU of `odometry.imu`                               | `odometry_gate.imu_topic`, monitor `imu_topic`, `leveling.imu_topic`, the preset's IMU parameter                        |
   | no IMU                                                  | `wait_still:=false`, `leveling.enabled: false`, monitor `imu_topic: ""`                                                 |
   | the LiDAR of `odometry.lidars`                          | the preset's LiDAR parameter (FAST-LIO `common.lid_topic`)                                                              |
   | `odometry.params_file` (`<package>/<path>` or absolute) | the preset's file argument (`fast_lio_params_file`)                                                                     |
   | `cloud_topic`, else the LiDAR when `pointcloud2`        | `grid_mapper_node.cloud_topic`, `localization_node` `scan_match.cloud_topic`                                            |
   | the LiDAR                                               | `lidar_sector_node` `input.type`, `input.livox_topic` / `input.pointcloud_topic`, `input.frame`, `memory.lower_fov_deg` |
   | a LiDAR of `type: laserscan`                            | `lidar_sector_node` `front.k: 1`, `safety.k: 1` (one point per ray)                                                     |

The stack starts no vendor package besides the optional `robot_driver`: the vendor's driver, LiDAR
driver and robot model run from their own workspace and the stack reads their topics.

A robot driver package provides `launch/bringup.launch.py` (or the file named) accepting
`namespace` (always passed, also when it is empty); it publishes the topics of `robot.driver`,
the LiDAR and IMU of `robot.sensors` and the URDF TF, and subscribes the command topic.

The tests that need the whole stack (node names against each package, shipped overrides) live in
the product, not here: the tests of this repository use stub packages (`test/product` is a stub
product).

`dharma_bringup.testing` holds the pure helpers those product tests call.
`package_defaults(entry, files)` turns one `dharma.console` entry point (`nodes()`) and its loaded
default parameter files into the default of every parameter of its nodes (the package file wins
over the configuration field). `restated(overrides, defaults, allowed)` returns `node:parameter`
for each override in a parameter file that only restates that default, except the allowed ones;
values are compared after the configuration's own conversion, so `[""]` restates `()`.

```python
for ep in entry_points(group='dharma.console'):
    info = ep.load()()
    files = [bringup.load_params(share(info['package'], f)) for f in info['defaults']]
    defaults.update(testing.package_defaults(info, files))
assert testing.restated(bringup.load_params(stack_yaml), defaults, ALLOWED) == []
```

## Build

Builds with [`dharma_utils`](../../core/dharma_utils) and
[`dharma_interfaces`](../../core/dharma_interfaces). The stack packages
it starts are run dependencies. All of them are in `src/dharma`, so `rosdep install` resolves
every key of `package.xml`.

```bash
cd Dharma                          # the hub workspace: the stack is in src/dharma
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to dharma_bringup
colcon test --packages-select dharma_bringup
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one folder per part in the hub:
[utils](../../core/dharma_utils) ·
[interfaces](../../core/dharma_interfaces) ·
[odometry](../../estimation/dharma_odometry) ·
[localization](../../estimation/dharma_localization) ·
[perception](../../perception/dharma_perception) ·
[mapping](../../estimation/dharma_mapping) ·
[navigation](../../navigation/dharma_navigation) ·
[control](../../navigation/dharma_control) ·
[health](../dharma_health) ·
[console](../dharma_console) ·
**bringup** ·
[rviz](../../tools/dharma_rviz) ·
[sim](../../tools/dharma_sim).

A robot product carries a Dharma release in its `src/dharma` (`scripts/update_stack.sh <tag>`)
and passes its robot and site values in its own parameter files, on top of the package defaults
in `config/`. Releases follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_bringup is released under the [Apache License 2.0](LICENSE).
