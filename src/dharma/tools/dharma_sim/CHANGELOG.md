# Changelog

All notable changes to dharma_sim. Format: [Keep a Changelog](https://keepachangelog.com), versions
follow [SemVer](https://semver.org).

## [Unreleased]

## [0.4.0] - 2026-12-08

### Removed

- The deprecated constants `LIO_ODOMETRY_TOPIC` and `LIO_CLOUD_TOPIC` of `core/interfaces.py`:
  read `lio_topic` and `lio_cloud_topic` of `dharma_sim.utils.files.sim_config()`.

### Changed

- The short `docs/README.md` is removed: it repeated this README, whose header no longer links it.
- `config/stack.yaml` no longer names the estimator's outputs: `odometry_monitor_node`
  `odom_topic` and `imu_topic`, `localization_node` `lio_odom_frame`, `lio_body_frame`,
  `imu_frame`, `leveling.imu_topic` and `scan_match.cloud_topic`, `grid_mapper_node`
  `cloud_topic` and `lidar_sector_node` `input.pointcloud_topic`. dharma_bringup's `sim()`
  derives them from what the simulator publishes for the robot file, so a product whose robot
  file names other ones no longer restates them in its `sim.yaml`. Needs dharma_bringup with
  `launch.sim_estimator`; for dharma_sim's own robot the values are the same.
- `config/stack.yaml` no longer names the health monitor's `sensors.topics` and
  `degradation.rules` (`cloud_registered_body`, `Odometry`): dharma_bringup's `sim()` derives
  them from the simulator's outputs too, so health watches a product's renamed estimator topics.
  `clock.enabled: false` stays.

- The simulated sensor's and estimator's names are no longer code defaults (A2): `lio_topic`,
  `lio_cloud_topic`, `lio_odom_frame`, `lio_body_frame`, `imu_topic`, `lidar.frame` and
  `lidar.imu_frame` default to empty, and only `config/sim.yaml` names them. A launched simulator
  publishes on the same topics and frames. A node started without that file and without a robot
  description of these names now refuses to start and lists the empty parameters, instead of
  naming a Livox and FAST-LIO the robot may not have. `SimConfig()` no longer carries the
  simulator's names: read them from `sim_config()`.

- The simulated sensor's and estimator's names are written in `config/sim.yaml`, which the launch
  always passes: `lio_topic`, `lio_cloud_topic`, `lio_odom_frame`, `lio_body_frame`,
  `imu_topic`, `lidar.frame` and `lidar.imu_frame`, with the values they had. The new parameters
  `lio_topic` and `lio_cloud_topic` replace the constants of `core/interfaces.py`, which stay one
  more step as deprecated aliases. The topics and frames the simulator publishes do not change.

### Added

- `dharma_sim.utils.files.sim_config(files, namespace)` returns the simulator's configuration as
  the launch gives it: the shipped `config/sim.yaml`, then the `sim_robot_node` sections of the
  given files (`robot_params`, `params_file`) in order. `dharma_bringup` reads the simulator's
  names there instead of from `SimConfig()` defaults or the `LIO_*` constants, which a later release
  empties (A2), and a product that renames an output in its own file renames it for the bringup
  too.
- `config/stack.yaml` sets `lidar_sector_node` `input.pointcloud_topic: /cloud_registered_body`
  and `input.frame: livox_frame`, the simulated cloud and LiDAR frame, so perception keeps reading
  the simulator once dharma_perception's defaults name no sensor. The topic is absolute, like the
  other estimator topics of the file.

- `config/stack.yaml` sets the estimator names that the package defaults of dharma_odometry,
  dharma_localization and dharma_mapping no longer carry, with the values the simulated robot
  publishes: `odometry_monitor_node` `odom_topic: /Odometry`, `imu_topic: /livox/imu` and
  `restart.at_origin: true` (a scenario's odometry restart starts over at the identity pose);
  `localization_node` `lio_odom_frame: camera_init`, `lio_body_frame: body`,
  `imu_frame: livox_imu_frame`, `leveling.imu_topic: /livox/imu` and
  `scan_match.cloud_topic: /cloud_registered_body`; `grid_mapper_node`
  `cloud_topic: /cloud_registered_body`. Under the simulator dharma_bringup derives nothing from
  the robot file, so without these the stack would start in the simulator with no odometry to
  watch, no bridge and no mapping. The topics are absolute because dharma_bringup puts the
  simulator's outputs at the root, also under `stack_ns`; relative names would resolve to
  `/<stack_ns>/<name>`, where nothing publishes. The values are those of dharma_sim's own
  `config/robot.yaml`: a product whose robot file names another odometry topic, cloud topic, IMU
  topic or IMU frame sets them in its `sim.yaml`.

### Fixed

- `sim.launch.py` also refuses a `params_file` or robot file key that a section other than `/**`
  would hide: any section that matches the node (`/*/sim_robot_node`, `/**/*`, the full name)
  and that rcl applies after the section holding the key, when an earlier file sets the key
  there. Before, only a `/**` section counted, so a robot file with a `/*/sim_robot_node`
  section silently beat a later file's `/**` or `/**/sim_robot_node` override. The error names
  the hiding section and the file that sets it. A node section a file writes after its own `/**`
  still overrides it.
- The camera TF tests wait for the static `base_link -> <camera.frame>` transform before they
  read it: under load `/tf_static` could arrive after the first tag on `/tf`, and
  `test_tags_are_under_the_camera_frame_like_a_detector` failed with a `TypeError` on `None`.

## [0.3.0] - 2026-12-07

Foxy support: ROS 2 Foxy (Ubuntu 20.04, Python 3.8) next to Humble and Jazzy.

### Added

- `config/stack.yaml` (`dharma_sim.utils.files.STACK_FILE`): the stack's parameters for the
  simulated robot, so the simulator's facts live in its own package and a product's `sim.yaml`
  can stay empty. It sets the PointCloud2 input of `lidar_sector_node`, the health monitor's
  watched topics and rules and its clock check off, and the dock station of `docking_node`
  (distance, the `sim/*` hooks, the charge confirmation). Each section is keyed `/**/<node>`
  and every name in it is relative (`cloud_registered_body`, `sim/sit`, rules
  `sensor:*/<topic>`), so it holds in any namespace. The hooks name the dock services the node
  serves (`dharma_sim.core.dock.DOCK_SERVICES`), one list for both.
  The values are the ones the template product's `sim.yaml` carried; nothing reads the file
  until the bringup passes it.
- `config/robot.yaml`: the simulated robot's profile, with every measured field written out
  (`base_height`, `footprint.*`, `limits.*`, the values of the template robot). The launch
  passes it when `robot_params:=` is empty, so the simulator alone and the stack nodes started
  with it no longer rely on the profile's placeholder defaults (S1). The tests build the robot
  from this file too (`test/conftest.py`), and a style test rejects a `RobotProfile(...)` built
  from the defaults in a test.
- `console.py` (entry point `dharma.console`): the nodes and their configurations for the
  Dharma console's menuconfig (dharma_console).
- A charging dock: a tag camera (`camera.*`) publishes the world's dock tags in view as TF
  `<camera.frame> -> <tag>` (field of view, range, incidence, walls hide them, noise), the world's
  `dock` (contacts `distance` in front of its tag) and the services `sim/sit`, `sim/stand`,
  `sim/charge/start`, `sim/charge/stop`; sitting ignores commands, charging needs the robot
  sitting on the contacts and fills the battery (`charge_per_hour`), and `battery` reports
  `power_supply_status` (charging, full, discharging). mall_loop has `charging_dock` on the
  west wall, so dharma_navigation's `docking_node` docks in the simulator.
- Topics and frames from the robot description: `robot.odometry` (`topic`, `cloud_topic`,
  `world_frame`, `body_frame`) names the estimator outputs, the IMU that `robot.odometry.imu`
  names (else the first in `robot.sensors.imus`) gives the IMU topic and frame, and any
  `robot.driver.*` parameter makes the driver topics and command type (`twist_stamped`) those
  of the description. A set `robot_ns` still wins over `robot.driver.namespace`, so the hub's
  `robot_ns:=r2` drives `/r2/cmd_vel`; the described namespace applies when `robot_ns` is
  empty. A described empty driver topic is not used. A described IMU frame that the TF tree
  already has (`base_link`, `lidar.frame`, the estimator frames, ...) is not used: the IMU keeps
  `lidar.imu_frame` and the node warns with the field name. Without a description the topics and frames are unchanged.

### Changed

- World tags declare `id`, `family` and `size` next to their place `at: [x, y, z, facing_deg]`,
  and the tag named by `dock.tag` has the role `dock` (`World.declared`, frame to
  `dharma_utils.io.SiteTag`; `World.tags` keeps the poses). A declared tag with a missing field
  or an unknown family stops the world from loading. The plain `[x, y, z, facing_deg]` form
  still loads as a plate without a declaration, so existing experiment worlds keep working; the
  site manager will report it as incomplete. mall_loop: `base_map` id 2, `patrol_start` id 3,
  `charging_dock` id 4 (role `dock`), all `tag36h11`, 0.16 m. `site:=` writes the declarations
  into the site's `tags.json`; a site that already has a map keeps its map and the surveyed
  poses of the world's tags, and its tags file follows the world: declarations and roles come
  from the world, and a tag the world no longer has is dropped (the old file stays as
  `tags.json.bak`). A site drawn before this change, or after `dock.tag` moved, needs no manual
  edit.
- The tag camera publishes every tag of the world; `camera.tags` is removed (it was
  `[charging_dock, patrol_start]`, so `base_map` was never published).
- Tidy-up: one-line docstrings (the details are in this README). No change in behaviour.
- Every module starts with `from __future__ import annotations`; ruff targets Python 3.8.
- Launch uses `dharma_utils.ros.launch.node` (`--log-level` as ROS arguments on every distro).
- Seeded generators from `dharma_utils.math.default_rngs` (the three sensor streams are children
  of one `SeedSequence`; on numpy < 1.17 other values, same guarantees).
- CI matrix Foxy, Humble and Jazzy.
- `initial_pose_hz` defaults to 0: the true pose is no longer sent to localization unless a
  bringup asks for it, because it hides localization problems (the stack localizes from a tag
  in view, `localization/start` or a 2D Pose Estimate, as on the robot). The topic is the
  relative `initialpose` (was `/initialpose`), so in a namespace it reaches the localization
  of that namespace, and its publisher exists only while the parameter is above 0.
- mall_loop has a third tag, `patrol_start`, on the shops' south wall in view of the start pose
  (2.5 m, 37 deg to the left, 53 deg incidence), and the camera publishes it by default
  (`camera.tags: [charging_dock, patrol_start]`). A stack on the default world localizes from it
  at the start without the true initial pose. A site drawn before this change keeps its old
  `tags.json` (a site with a map is not redrawn): delete it to get the new tag.
- Launch uses `dharma_utils.ros.launch` for its booleans and parameters (`boolean`,
  `parameters`, which applies `sim_time` and `parameter_files`) instead of parsing and assembling
  them itself. `use_sim_time:=on` now means true (it meant false here and true in the other
  packages), and `rviz:=` takes `yes`, `1` and `on` as well as `true`. Two behaviour changes come
  with the helper: a word that is not a boolean (`use_sim_time:=maybe`, `rviz:=maybe`) stops the
  launch with an error instead of meaning false, and a `robot_params:=` or `params_file:=` that
  does not exist stops the launch instead of being passed on.
- `robot_ns` defaults to empty (was `robot`): the driver topics are relative (`cmd_vel`, `odom`,
  `battery` in the node's namespace), like every other topic of the simulator, so it runs in the
  namespace it is started in without a parameter file. A bringup that wants `/robot/cmd_vel` sets
  `robot_ns:=robot`. RViz's remaps follow the same rule: with an empty `robot_ns` it uses the
  relative names. The default of `sites_dir` is named once, as `dharma_sim.utils.files.SITES_DIR`
  (`/tmp/dharma_sim/sites`, unchanged), so a bringup can import it instead of restating it.
- **Breaking:** the launch reads the given parameter files and stops with a `ValueError` when a
  `/**/sim_robot_node` section, or any other section that matches the node (its full name such
  as `/r1/sim_robot_node`, a wildcard name such as `/*/sim_robot_node` or `/r1/*`, or the same
  name written as nested keys) seen before the first `/**` section, sets a key that a `/**` section of the same or an earlier
  file also sets: every measured `robot.*` key of the robot profile. The error names the file,
  the keys and the section, and says to put them in the robot file's `/**` section or under
  `/**` in a later file. rcl applies the sections in the order their names first appear and
  `config/sim.yaml` names `/**/sim_robot_node` first, so such an override, a lowered
  `robot.limits.max_vx` for example, would silently lose to the profile; before this release a
  `robot.*` value under `/**/sim_robot_node` won. A key no `/**` section sets (`seed`) still
  works there. The old Foxy advice (a plain `sim_robot_node` section) reaches only a node in the
  root namespace.

### Fixed

- `config/sim.yaml` keys its node section as `/**/sim_robot_node` instead of `sim_robot_node`.
  A plain node name matches only a node without namespace, so a simulator pushed into a namespace
  (`/r1/sim_robot_node`) silently ran on its declared defaults instead of the package's file.
  Foxy does not match such a section, so there the launch hands the node its own copy of each
  such file with the section under `/**` (`dharma_utils.ros.launch.parameters`; needs
  dharma_utils with #28). The launch passes the node's namespace (`namespace=`), so that
  dharma_utils checks the files against the node's real full name: on Foxy a file that names the
  node both as `/**/sim_robot_node` and as `/r1/sim_robot_node` stops the launch. The launch
  arguments win as before.
- Relative topic names: the FAST-LIO outputs are `Odometry` and `cloud_registered_body` (were
  `/Odometry` and `/cloud_registered_body`) and the `imu_topic` default is `livox/imu` (was
  `/livox/imu`). In the root namespace nothing changes; in a namespace the simulator publishes
  under `/<namespace>/`, so two simulated robots no longer share one odometry, cloud and IMU.
  The driver topics already follow `robot_ns` (absolute when set, relative when empty).
- Foxy: `world:=`, `scenario:=` and `robot_ns:=` win over `config/sim.yaml` (Foxy's rcl applies
  entries under the node's name over the `/**` dict of the launch file);
  `dharma_utils.ros.launch.node_overrides`.
- Python 3.8: no `itertools.pairwise`, no `zip(strict=)`.
- Node test fixtures use `compat.init` / `compat.try_shutdown`.
- The tag camera publishes its tags like a detector on a real camera: under the optical frame
  `camera.frame` (default `camera_color_optical_frame`), with the static
  `base_link -> <camera.frame>` of its mount and the stamp of the image (`latency.camera_sec`,
  default 0.08 s, before it is published). The tags were `base_link -> <tag>` stamped at the
  publication, where dharma_localization's tag input never looks, so fiducial localization
  did not run on the simulator.

## [0.2.0] - 2026-10-23

### Added

- Odometry drift model (random walk per metre, scale error, yaw bias), seeded.
- Sensor latency (stamps `t - L` showing the state of that time) and command latency.
- Scenario files (`scenario_file`, `config/scenarios`): seed, timed moving obstacles, sensor
  dropouts, odometry restarts, latency and drift overrides.
- Mid-360 model: vertical fov -7..52° from the mount height, min / max range, floor returns,
  point dropout; walls and circles with heights.
- Footprint collisions: `sim/collision` (Bool, latched), the body stops on contact.
- Simulated IMU on `/livox/imu` (in g), so localization levels and brings the bridge up at once.
- Diff-drive kinematics and accelerations from `robot.*`; typed, validated parameters.
- Tags in world files, written to the site's `tags.json`.
- Launch arguments `params_file`, `robot_params`, `use_sim_time`, `log_level`, `scenario`.
- Unit tests for core, node and launch tests, style test, shared tooling and CI.

### Changed

- Package split into `core/` (pure), `utils/` and a thin `DharmaNode`.
- `localization/status` is `LocalizationStatus`: `/initialpose` while `NONE`.
- Frames from `robot.frames`, FAST-LIO frames and the LiDAR mount from parameters.
- Site fixture writes the map itself (map_server PGM + YAML with size and CRC) and uses
  `dharma_utils.io` for tags and routes; `config/routes/mall_loop.csv` in the dharma_utils format.
- Empty launch arguments never override parameter files; depends on dharma_utils, deps.repos at main.

### Fixed

- Perfect odometry and stamps at `now()` (S1).
- Ray cast blind from inside a circle; no collisions; LiDAR ignoring the vertical fov and the
  minimum range (#10).
- `imu_in_lidar` sign: the IMU is at (+0.011, +0.02329, -0.04412) in `livox_frame` (#11).
- Fixed dt per timer tick (time dilation under load): the measured dt is integrated (#14).

### Removed

- Demo POIs and tour in the site fixture, `pois.json` / `tours.json`.
- `autostart_nav` (used the old SetBool `navigation/start_nav`; products start navigation).
- dharma_mapping dependency; ament_flake8 / pep257 / copyright tests, `test_node_members.py`.

## [0.1.0] - 2026-10-18

### Added

- Split out of Molly (with the Pashupati history it grew from) as part of the Dharma stack.

### Changed

- Packages renamed `molly_*` → `dharma_*`; default paths under `~/dharma` and `~/.dharma`.
