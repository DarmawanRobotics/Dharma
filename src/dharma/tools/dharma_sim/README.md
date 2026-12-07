<div align="center">

# dharma_sim

**A software-in-the-loop robot for the whole stack: kinematic body, ray-cast Livox Mid-360,
drifting LiDAR-inertial odometry, latency and dropouts from seeded scenarios, and a ready
site for end-to-end tests. No Gazebo, no GPU.**

[![CI](https://github.com/DarmawanRobotics/dharma_sim/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_sim/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Node](#node) · [Models](#models) · [Scenarios](#scenarios) · [Parameters](#parameters) · [Launch](#launch) · [Build](#build)

</div>

---

A product runs its own bringup against it (odometry external) and drives it like the real
robot; its end-to-end tests run the same way in CI.

## Node

`sim_robot_node` stands in for the robot driver, the LiDAR, its IMU and FAST-LIO:

| On the robot               | In the simulator                                                                                                              |
| -------------------------- | ----------------------------------------------------------------------------------------------------------------------------- |
| driver                     | subscribes `/<ns>/cmd_vel`; publishes `/<ns>/odom` (twist, `robot.frames.odom` -> `base`) and `/<ns>/battery`                 |
| Livox Mid-360 + FAST-LIO2  | `cloud_registered_body` (PointCloud2 in `body`), `Odometry` and TF `camera_init -> body`, `livox/imu` (Imu, in g)             |
| URDF                       | static TF `base_link -> livox_frame -> livox_imu_frame` and `base_link -> <camera.frame>` (the mount of the tag camera)       |
| a pose estimate (optional) | `initialpose` at the true pose while `localization/status` is `NONE` or not yet published; off unless `initial_pose_hz` > 0   |
| inspection at a stop point | `sim/inspect` (`std_srvs/Trigger`) answers `clear`                                                                            |
| camera + tag detector      | TF `<camera.frame> -> <tag>` for each tag of the world, stamped like its image, while in view, in range, not hidden by a wall |
| charging dock              | `sim/sit`, `sim/stand`, `sim/charge/start` (sitting on the world's `dock` contacts), `sim/charge/stop`; `battery` charges     |
| people and boxes           | `sim/obstacles` (`geometry_msgs/PoseArray`, map frame) replaces the dynamic circles                                           |
| the truth                  | `sim/ground_truth` (PoseStamped, `robot.frames.map`), `sim/collision` (Bool, latched; true on contact, the body stops there)  |

With dharma_localization's bridge (`odom -> camera_init`, `body -> base_link`) this gives
`odom -> base_link`; the IMU lets the bridge level at once, and the cloud is dense enough for
dharma_perception (well above `blind.min_points` in the height band).

The topics and frames above are those of [config/sim.yaml](config/sim.yaml) (`lio_topic`,
`lio_cloud_topic`, `lio_odom_frame`, `lio_body_frame`, `imu_topic`, `lidar.frame`,
`lidar.imu_frame`), which the launch always passes. A product may set them in its
`robot_params` or `params_file` as well: `dharma_sim.utils.files.sim_config(files, namespace)`
merges config/sim.yaml with the sections of those files that apply to `sim_robot_node`, in the
launch's order, so another package (dharma_bringup) reads the names the simulator publishes. Pass
it the same files and namespace as the launch. The robot description (`robot.*`, see
[dharma_utils](https://github.com/DarmawanRobotics/dharma_utils)) replaces them where it sets a
value:

| Described                                                      | Replaces                                                                             |
| -------------------------------------------------------------- | ------------------------------------------------------------------------------------ |
| `robot.odometry.topic` / `cloud_topic`                         | `lio_topic` / `lio_cloud_topic` (`Odometry` / `cloud_registered_body`)               |
| `robot.odometry.world_frame` / `body_frame`                    | `lio_odom_frame` / `lio_body_frame` (`camera_init` / `body`)                         |
| the IMU `robot.odometry.imu` names, else the first listed one  | `imu_topic` and `lidar.imu_frame` (an IMU without a `frame` keeps `lidar.imu_frame`) |
| any `robot.driver.*` parameter: its namespace, topics and type | `robot_ns`; an empty driver topic is not used; `twist_stamped` takes `TwistStamped`  |

A set `robot_ns` still wins over `robot.driver.namespace`: relative driver topics go under
`/<robot_ns>/`, as the hub builds them (its control and health use `/<robot_ns>/...`). The
described namespace applies only when `robot_ns` is empty. A described IMU frame that is already
in the TF tree (`base_link`, `map`, `odom`, `lidar.frame`, `camera.frame`, the estimator world or
body frame) is not used: the sim would send it as a child of `lidar.frame` and make a cycle or a
second parent. The IMU then keeps `lidar.imu_frame`, and the node warns with the field name. Without a description the node
uses the names of `config/sim.yaml`. The LiDAR sections (`robot.sensors.lidar.*`)
are declared but not simulated: the scan is the estimator's cloud.

The tag camera publishes what a detector on a real camera does (dharma_perception's
`aruco_detector_node`, apriltag_ros): each tag under the optical frame of the camera
(`camera.frame`: z ahead, x right, y down) with the stamp of its image, and the camera on the
URDF (`camera.mount_xyz`, `camera.yaw_deg`). dharma_localization's tag input
(`tag.camera_frame`) and dharma_navigation's `docking_node` find the tags there. A detection
arrives `latency.camera_sec` after its image; keep that above the odometry period plus
`latency.odometry_sec`, so the odometry of the image time is out before the detection.

The simulator does not tell localization where the robot is: the stack localizes as on the
robot, from a tag in view, `localization/start` or a 2D Pose Estimate. In mall_loop the tag
`patrol_start` on the shops is in view of the start pose (2.5 m ahead, 37 deg to the left), so a
stack with the drawn site's tags localizes without help. `initial_pose_hz` > 0 sends the true
pose on `initialpose` (relative, so `/<namespace>/initialpose` in a namespace) while
localization is `NONE`. That starts a run without a tag in view, and it hides
localization problems: use it for tests that are not about localization.

The world file is the source of the site's tags. Each plate has `id`, `family`, `size` (m, the
black square) and its place (`at: [x, y, z, facing_deg]`); the tag named by `dock.tag` gets the
role `dock`. A plate written as `[x, y, z, facing_deg]` has a pose and no declaration.
`site:=` writes them into the site's `tags.json` (dharma_utils' tags file), each surveyed at its
true pose. A site that already has a map keeps its map, its routes and the surveyed poses of the
world's tags; the declarations come from the world on every launch. The world decides which tags
the site has: a tag the world no longer has leaves `tags.json`, and a role (`dock`) follows
`dock.tag`, so moving the dock leaves one dock tag. The previous file stays as `tags.json.bak`.

Every topic and service name is relative, so in a namespace the node publishes
`/<namespace>/Odometry`, `/<namespace>/cloud_registered_body`, `/<namespace>/livox/imu`,
`/<namespace>/sim/ground_truth` and so on. Only TF (`/tf`, `/tf_static`) stays global, as in
the whole stack. The driver topics follow `robot_ns`: by default it is empty and they are
relative too (`cmd_vel`, `odom`, `battery` in the node's namespace), and a name there makes them
absolute (`/<robot_ns>/cmd_vel`). To run the simulator in the namespace of the stack, start it
there (`PushRosNamespace` in the including launch file). An empty `robot_ns:=` launch argument
means "from the parameter files". RViz (`rviz:=true`) is remapped to `/<robot_ns>/battery` and
`/<robot_ns>/cmd_vel` when `robot_ns:=` is set, and uses the relative names otherwise. A product
that wants a global name sets it with a leading slash (`imu_topic`) or remaps it.

## Models

All in `dharma_sim/core` (pure Python + numpy, unit-tested):

| Module            |                                                                                                                                                      |
| ----------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------- |
| `world.py`        | walls (segments) and pillars / people / boxes (circles), each with a height; ray casting (also from inside a circle) and footprint collision queries |
| `body.py`         | omni or diff body (`robot.kinematics`), `robot.limits` accelerations, integrates the measured dt (clamped to `max_dt`), stops and latches on contact |
| `lidar.py`        | Mid-360: rings over the vertical fov -7°..52° from the mount height, 0.1-40 m, floor returns, range noise, random point dropout                      |
| `odometry.py`     | drift `T_odom_base <- T_odom_base * xi`, `xi ~ N(dT, Sigma ds)` plus scale error and yaw bias; FAST-LIO pose through the URDF IMU offset             |
| `latency.py`      | stamps `t - L` showing the state of that time (pose history); commands act `L` after they arrive, zero once stale                                    |
| `imu.py`          | specific force in g and yaw rate                                                                                                                     |
| `scenario.py`     | seeded scenario files (below)                                                                                                                        |
| `dock.py`         | tag camera (field of view, range, incidence, walls, noise; tags in its optical frame) and the dock station (sit, stand, charge on the contacts)      |
| `simulation.py`   | everything above on one clock                                                                                                                        |
| `site_fixture.py` | a site from a world: `map.pgm` + `map.yaml` (map_server trinary, size and CRC), `tags.json`, `routes/*.csv` (dharma_utils.io)                        |

The IMU sits at (+0.011, +0.02329, -0.04412) m in `livox_frame` (Livox manual; FAST-LIO's
`extrinsic_T` is the LiDAR in the IMU frame, its negative). The body is planar: no gait,
pitch or roll, no ceiling.

## Scenarios

[config/scenarios](config/scenarios) (YAML; times in seconds since start):

```yaml
seed: 3 # replaces the seed parameter: the same file gives the same run
latency: { lidar_sec: 0.15, odometry_sec: 0.05, command_sec: 0.05 }
odometry: { sigma_x: 0.01, scale_error: 0.01, yaw_bias_deg_per_m: 0.1 }
obstacles: # circles from start to end (default: forever), moving with vx, vy
  - { start: 8.0, end: 30.0, x: -1.5, y: -4.2, vy: 0.15, radius: 0.25, height: 1.7 }
dropouts: # sensor: lidar | odometry | imu | all, silent for duration
  - { start: 10.0, duration: 1.5, sensor: lidar }
odometry_restarts: [40.0] # FAST-LIO restarts: camera_init at the current pose
```

| Scenario          |                                                                     |
| ----------------- | ------------------------------------------------------------------- |
| `drift`           | 1 % scale error, yaw bias and noise: localization corrections       |
| `person_crossing` | a person crosses the corridor, a box stays on the route             |
| `sensor_faults`   | LiDAR, odometry and full dropouts, an odometry restart, late stamps |

## Parameters

Typed parameters with ranges and descriptions (`ros2 param describe /sim_robot_node <name>`);
the robot (kinematics, footprint, base_height, limits, frames) comes from the shared `robot.*`
profile. Defaults: [config/sim.yaml](config/sim.yaml), its section keyed `/**/sim_robot_node`
so that it applies to the node under any namespace (`/r1/sim_robot_node`). Without
`robot_params:=` the launch passes [config/robot.yaml](config/robot.yaml), the simulated robot:
it writes out every measured field (`base_height`, `footprint.*`, `limits.*`), because the stack
does not start on placeholders for the body and the brakes. The tests take the robot from the same file.

[config/stack.yaml](config/stack.yaml) holds the stack's parameters for the simulated robot:
what differs from the package defaults because the robot is this simulator, each section keyed
`/**/<node>` (any namespace). dharma_bringup's `sim()` passes it to the stack nodes it starts
with the simulator, after the product's `stack.yaml` and before its `sim.yaml`. Under the
simulator the bringup derives nothing from the robot file, so this file sets every estimator name
the package defaults leave empty, with the values of this package's own
[config/robot.yaml](config/robot.yaml). A product whose robot file names other estimator outputs
(`robot.odometry.topic`, `robot.odometry.cloud_topic`, its IMU's topic or frame) sets them in its
`sim.yaml`: `odometry_monitor_node` `odom_topic` and `imu_topic`, `localization_node`
`imu_frame`, `leveling.imu_topic` and `scan_match.cloud_topic`, `grid_mapper_node`
`cloud_topic`, `lidar_sector_node` `input.pointcloud_topic`. A product that keeps the simulator's outputs needs no simulator section.

The estimator topics are absolute: the bringup puts the simulator's outputs at the root, also
under `stack_ns` (remapped), so the odometry monitor, localization and mapping read them there.
The other names are relative: the bringup moves the health monitor's watched topics to the root
itself, and in a namespace docking calls `/<namespace>/sim/sit`. The health rules match the resolved name, so they are
written `sensor:*/<topic>` to hold in any namespace.

| Node                    | Parameters                                                                          | Why                                                                         |
| ----------------------- | ----------------------------------------------------------------------------------- | --------------------------------------------------------------------------- |
| `lidar_sector_node`     | `input.type: pointcloud2`                                                           | the simulator publishes a PointCloud2, no Livox CustomMsg                   |
| `lidar_sector_node`     | `input.pointcloud_topic: /cloud_registered_body`, `input.frame: livox_frame`        | the simulated deskewed cloud and the simulated LiDAR's frame                |
| `odometry_monitor_node` | `odom_topic: /Odometry`, `imu_topic: /livox/imu`                                    | the simulator is the estimator (`method` external)                          |
| `odometry_monitor_node` | `restart.at_origin: true`, `restart.after_gap: false`                               | a scenario's odometry restart starts over at the identity pose, as FAST-LIO |
| `localization_node`     | `lio_odom_frame: camera_init`, `lio_body_frame: body`, `imu_frame: livox_imu_frame` | the simulated estimator's frames for mode bridge                            |
| `localization_node`     | `leveling.imu_topic: /livox/imu`, `scan_match.cloud_topic: /cloud_registered_body`  | the simulated IMU and the deskewed cloud                                    |
| `grid_mapper_node`      | `cloud_topic: /cloud_registered_body`                                               | mapping integrates the simulated deskewed cloud                             |
| `health_monitor_node`   | `sensors.topics`, `degradation.rules`                                               | watch `cloud_registered_body` (5 Hz) and `Odometry` (8 Hz)                  |
| `health_monitor_node`   | `clock.enabled: false`                                                              | the simulator runs on this computer's clock                                 |
| `docking_node`          | `goal.distance: 0.75`                                                               | the contacts of the mall_loop dock, 0.75 m in front of its tag              |
| `docking_node`          | `hooks.*`: `sim/sit`, `sim/charge/start`, `sim/charge/stop`, `sim/stand`            | the simulator's dock services (`DOCK_SERVICES` in `core/dock.py`)           |
| `docking_node`          | `charge.confirm_timeout_sec: 30.0`                                                  | the simulated battery reports charging, so the confirmation is tested       |

The Dharma console's menuconfig ([dharma_console](https://github.com/DarmawanRobotics/dharma_console))
lists these parameters, typed and checked (`console.py`, entry point `dharma.console`).

| Parameter                                            | Default                              |                                                    |
| ---------------------------------------------------- | ------------------------------------ | -------------------------------------------------- |
| `world_file` / `scenario_file`                       | `''` / `''`                          | path or name in `config/worlds` (`''`: mall_loop)  |
| `robot_ns`                                           | `''`                                 | driver namespace (`''`: relative driver topics)    |
| `seed`                                               | `0`                                  | RNG seed (a scenario's seed wins)                  |
| `rate_hz` / `odom_rate_hz` / `imu_rate_hz`           | `100` / `20` / `50`                  | physics, `lio_topic`, IMU (0: off)                 |
| `max_dt` / `cmd_timeout_sec`                         | `0.1` / `0.5`                        | longest physics step, stale command                |
| `lidar.rate_hz` / `rings` / `azimuth_rays`           | `10` / `16` / `360`                  |                                                    |
| `lidar.fov_min_deg` / `fov_max_deg`                  | `-7` / `52`                          | vertical field of view                             |
| `lidar.range_min` / `range_max` / `noise_m`          | `0.1` / `40` / `0.01`                | m                                                  |
| `lio_topic` / `lio_cloud_topic`                      | `Odometry` / `cloud_registered_body` | estimator outputs (relative)                       |
| `lio_odom_frame` / `lio_body_frame`                  | `camera_init` / `body`               | estimator world and body frames                    |
| `imu_topic`                                          | `livox/imu`                          | IMU (Imu, in g)                                    |
| `lidar.frame` / `imu_frame`                          | `livox_frame` / `livox_imu_frame`    | URDF frames of the LiDAR and its IMU               |
| `lidar.mount_xyz` / `imu_xyz`                        | URDF / Livox manual                  | `lidar.frame` in `base_link`, IMU in `lidar.frame` |
| `odometry.sigma_x` / `sigma_y` / `sigma_yaw_deg`     | `0.005` / `0.005` / `0.1`            | per sqrt(m) travelled                              |
| `odometry.scale_error` / `yaw_bias_deg_per_m`        | `0` / `0`                            |                                                    |
| `latency.lidar_sec` / `odometry_sec` / `command_sec` | `0.05` / `0.01` / `0.02`             | s                                                  |
| `latency.camera_sec`                                 | `0.08`                               | s, the age of a tag when it is published           |
| `obstacle_radius` / `obstacle_height`                | `0.25` / `1.7`                       | `sim/obstacles` circles (live)                     |
| `initial_pose_hz`                                    | `0`                                  | true pose on `initialpose` while NONE (0: off)     |
| `camera.rate_hz` / `fov_deg` / `range_max`           | `10` / `80` / `4.0`                  | tag camera (0 Hz: off), every tag of the world     |
| `camera.frame`                                       | `camera_color_optical_frame`         | optical frame the tags are under                   |
| `camera.mount_xyz` / `yaw_deg`                       | `[0.30, 0, 0.25]` / `0`              | camera in `base_link`, `yaw_deg: 180`: rear        |
| `charge_per_hour`                                    | `1.0`                                | battery gained per hour on the dock                |

## Launch

```bash
ros2 launch dharma_sim sim.launch.py robot_params:=robot.yaml site:=mall_loop
ros2 launch dharma_sim sim.launch.py scenario:=person_crossing rviz:=true
# a person steps onto the route
ros2 topic pub --once /sim/obstacles geometry_msgs/msg/PoseArray "{poses: [{position: {x: 2.0, y: -3.0}}]}"
```

| Argument                     | Default                 |                                                                                                      |
| ---------------------------- | ----------------------- | ---------------------------------------------------------------------------------------------------- |
| `params_file`                |                         | parameters on top of the package defaults; a set file must exist                                     |
| `robot_params`               |                         | the product's robot profile; must exist if set; empty: `config/robot.yaml` (the simulated robot)     |
| `use_sim_time` / `log_level` | / `info`                | empty never overrides a params file; true/1/yes/on or false/0/no/off, else an error                  |
| `world` / `scenario`         |                         | file or name (empty: from the params files)                                                          |
| `robot_ns`                   |                         | driver namespace (empty: from the params files)                                                      |
| `site`                       |                         | draw this site (map, tags, the world's route); with a map there, only its tag declarations           |
| `sites_dir`                  | `/tmp/dharma_sim/sites` | where `site` is drawn (`dharma_sim.utils.files.SITES_DIR`)                                           |
| `rviz`                       | `false`                 | RViz with the [dharma_rviz](https://github.com/DarmawanRobotics/dharma_rviz) layout (a boolean word) |

[config/routes/mall_loop.csv](config/routes/mall_loop.csv) is a taught loop of the mall world
with one stop point; `site:=` copies it into the site's `routes/`.

Where a `params_file` override wins. The node gets, in this order, `config/sim.yaml` (section
`/**/sim_robot_node`), the robot profile (`config/robot.yaml` or `robot_params:=`, section
`/**`), `params_file`, then the set launch arguments. Humble and Jazzy rcl keep one section per
name across all the files: a later file's values are laid over the section of the same name, and
the sections are applied in the order their names first appear. The last applied value wins.

| Section in `params_file` | Applied                | `sim.yaml` keys | `robot.*` keys            |
| ------------------------ | ---------------------- | --------------- | ------------------------- |
| `/**`                    | the profile's, last    | wins            | wins                      |
| `/r1/sim_robot_node`     | after `/**`            | wins            | wins (only under `r1`)    |
| `/**/sim_robot_node`     | first, before `/**`    | wins            | refused: the launch stops |
| `sim_robot_node`         | only for the root node | ignored in `r1` | ignored in `r1`           |

So write overrides under `/**`, or change `robot.*` values in the robot profile itself. rcl
would ignore a key under `/**/sim_robot_node` that the profile (or any `/**` section of the same
or an earlier file) also sets: every measured `robot.*` key, the limits included. The same holds
for any other section that matches the node and that a file names before its first `/**`
section: the full name (`/r1/sim_robot_node`), a wildcard name (`/*/sim_robot_node`, `/r1/*`;
`*` is one name, `**` any number) or the same name written as nested keys. So the launch reads the files first and stops with a `ValueError` that names the file,
the keys and the section, and says to put them in the robot file's `/**` section or under `/**`
in a later file, instead of running on the profile's values; a key no `/**` section sets
(`seed` above) still works there. Foxy's rclpy matches only `/**` and
the exact full name, and applies the full name over `/**` whatever the file order. So on Foxy the
launch hands the node its own copy of each parameter file with a `/**` or `/**/` section, the
values resolved as above and put under `/**` (`dharma_utils.ros.launch.parameters`), so the
table holds on Foxy, Humble and Jazzy (`test_where_a_params_file_override_wins`).

The launch arguments come last and win on every distro: launch_ros writes them under the node's
full name when a namespace is pushed, and dharma_utils also writes them in a file under the full
name, so on Foxy they beat a full-name section at the root too. The launch passes the namespace
the node gets (its own, or the one pushed with `PushRosNamespace`) to
`dharma_utils.ros.launch.parameters(..., namespace=)`, so that this file and the check of the
Foxy copies use the real full name: on Foxy a parameter file that names the node both as
`/**/sim_robot_node` and as `/r1/sim_robot_node` stops the launch with a `ValueError`.

## Build

Needs [`dharma_utils`](https://github.com/DarmawanRobotics/dharma_utils) and
[`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces) (`deps.repos`).

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_sim.git
vcs import . < dharma_sim/deps.repos
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test && colcon test-result --verbose
```

Tests: `test/unit` (core, no ROS), `test/ros` (in-process node and launch tests),
`test/test_style.py`. Lint: `pre-commit run --all-files`.

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one repository per part:
[utils](https://github.com/DarmawanRobotics/dharma_utils) ·
[interfaces](https://github.com/DarmawanRobotics/dharma_interfaces) ·
[odometry](https://github.com/DarmawanRobotics/dharma_odometry) ·
[localization](https://github.com/DarmawanRobotics/dharma_localization) ·
[perception](https://github.com/DarmawanRobotics/dharma_perception) ·
[mapping](https://github.com/DarmawanRobotics/dharma_mapping) ·
[navigation](https://github.com/DarmawanRobotics/dharma_navigation) ·
[health](https://github.com/DarmawanRobotics/dharma_health) ·
[console](https://github.com/DarmawanRobotics/dharma_console) ·
[rviz](https://github.com/DarmawanRobotics/dharma_rviz) ·
**sim**.

A robot product pins released versions in its `.repos` file (vcstool) and passes its robot and
site values in its own parameter files, on top of the package defaults in `config/`. Releases
follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_sim is released under the [Apache License 2.0](LICENSE).
