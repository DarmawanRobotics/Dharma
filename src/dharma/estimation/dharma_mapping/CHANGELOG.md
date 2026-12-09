# Changelog

All notable changes to dharma_mapping. Format: [Keep a Changelog](https://keepachangelog.com), versions
follow [SemVer](https://semver.org).

## [Unreleased]

### Added

- `site/declare_tag`, `site/edit_tag`, `site/delete_tag` (`dharma_interfaces/SetTag`): one tag
  of the active site's `tags.json`, found by its name (dharma_bridge's `record_tag`, `edit_tag`,
  `delete_tag`). A declared tag is AprilTag `tag36h11` with the TF frame `tag36h11:<id>`; the
  same name, id and size is kept with its pose, another id or size needs `replace`, and
  `replace` with the same id and size declares it anew without its pose (to survey a tag anew
  that localizes the robot); a pose without declaration under `tag36h11:<id>` (an older file,
  also renamed) becomes the declared tag, and an edit gives it no id or size. Ids, names, frames
  and the dock role are held once per site; a name may not be another tag's frame. An edit keeps
  the pose on a rename and clears it for another id, size or family (a frame named after its id
  follows a new id). The read, the change and the write hold dharma_utils `io.locked`, the lock
  localization takes to save a recording. After a change the site manager publishes `site/tags`
  at once and hands the file to localization again. A `tags.json` with problems is left
  untouched (refused). The answer names the active `site` whose file it changed.
- `site/tags` carries each tag's `name` (its frame when the file names none), `surveyed` and
  map pose `x`, `y`, `z`, `yaw` (the way the printed tag faces); a new survey shows within
  `refresh_sec`. Two tags with one name are a note in `site/status`; a mapping reset keeps the
  names with the declarations.
- A site's charging point: `site/set_charging_point` (`dharma_interfaces/SetChargingPoint`, x,
  y, yaw in the map frame) stores it in `<site>/charging_point.json`, written atomically with a
  `.bak`; refused when no site is loaded, while not localized and for non-finite values.
  `site/status` carries it (`has_charging_point`, `charging_x`, `charging_y`, `charging_yaw`)
  and the file is followed like `tags.json`: an edit or removal is published within
  `refresh_sec`, a broken file is a note. A mapping reset archives it with the map. docking_node
  docks there when the site has no dock tag (the app's `mark_dock` and `dock_start`).
- A site's docked pose, the robot's map pose while it rests on its charging pile:
  `<site>/dock_pose.json` (`x`, `y`, `yaw`, `frame: map`, `marked`; `marked` may be left out in a
  file written by hand). `site/set_dock_pose` (`dharma_interfaces/SetDockPose`: site, x, y, yaw)
  writes it atomically with a `.bak`; refused when no site is loaded, for another site than the
  active one and for non-finite values (localization records it on the pile and judges that
  itself). `site/clear_dock_pose` (`std_srvs/Trigger`) moves it to `dock_pose.json.bak`.
  `site/status` carries it (`has_dock_pose`, `dock_x`, `dock_y`, `dock_yaw`), the file is followed
  like `charging_point.json`, a mapping reset archives it with the map, and a site with only a
  docked pose has content worth keeping.

### Changed

- `mapping/start` continues a site while localization reports the source `dock` (the docked pose
  was recorded in the site's frame), as for a tag or a pose estimate; `carried_over` does not
  count, like `origin`.
- route_recorder_node takes the robot pose from `localization/pose`, subscribed only while it
  records, instead of looking up `map -> base` on TF: idle it listens to no `/tf` (it kept a
  listener from the first route on). A pose older than `max_tf_age_sec`, ahead of the clock or
  in another frame than `robot.frames.map` gives no waypoint, and recording without any pose for
  a second logs a warning: localization must publish the pose (`pose_hz` above 0, 10 by
  default).
- route_recorder_node and grid_mapper_node spin on rclpy's events executor where rclpy has one
  (Jazzy; `DHARMA_EVENTS_EXECUTOR=0` turns it off).

## [0.4.0] - 2026-12-08

### Changed

- The short `docs/README.md` is removed: it repeated this README, whose header no longer links it.
- **Breaking:** `grid_mapper_node.cloud_topic` has no default (it was `/cloud_registered_body`,
  a FAST-LIO topic). The product names its deskewed scan; while the parameter is empty, blank or
  not a valid topic name, `grid_mapper/start` fails with a message that names it, and the node
  logs the same error at start, instead of mapping from a topic the robot may not have.
  dharma_bringup sets the parameter from the robot description on a real robot; the simulator
  needs it set in dharma_sim's `config/stack.yaml`, because the sim launch skips that wiring.

## [0.3.0] - 2026-12-07

Foxy support: ROS 2 Foxy (Ubuntu 20.04, Python 3.8) next to Humble and Jazzy.

### Added

- `site_manager_node` publishes `site/tags` (`SiteTags`, latched): every tag the active site's
  `tags.json` declares (frame, id, family, size, role), surveyed or not. It is republished when
  the site changes or the file's declarations change, so detectors and docking follow a site
  switch without reading files.
- A tag without `id`, `family` or `size`, and two tags with the same family and id, are notes in
  `site/status` and warnings in the log, when a site loads and whenever they change while it is
  active; so are the problems of the file (an unknown family or role, a field that cannot be
  read). A file that cannot be read while the site is active keeps the last declarations on
  `site/tags` instead of publishing an empty table. A `tags.json` with poses only still loads;
  each of its tags is named until it is declared. A tag whose id does not fit an int32 or whose
  size does not fit a float32 is named too and left out of `site/tags`, so it can neither wrap
  onto another id nor stop the node.
- `console.py` (entry point `dharma.console`): the nodes and their configurations for the
  Dharma console's menuconfig (dharma_console).

### Changed

- A mapping reset archives the tag poses with the map and routes, and writes the declarations
  (id, family, size, role) back to `tags.json`, so a remapped site keeps its tags on `site/tags`.
  A `tags.json` that holds only declarations is no longer archived.
- Tidy-up: one-line docstrings (the details are in this README). No change in behaviour.
- Every module starts with `from __future__ import annotations`; ruff targets Python 3.8.
- Launch uses `dharma_utils.ros.launch.node`: respawn and `--log-level` where the distro has them
  (on Foxy a crashed node stays down).
- CI matrix Foxy, Humble and Jazzy.
- Launch builds the node parameters with `dharma_utils.ros.launch` (`boolean`, `sim_time`,
  `parameters`, `parameter_files`) instead of parsing booleans and assembling the list itself.
  `use_sim_time` and `start_mapping` now also take `1`, `yes`, `on` (and `0`, `no`, `off`) like
  every Dharma launch file; before, any word but `true` meant false. Two behaviour changes come
  with the helper: a word that is not a boolean (`use_sim_time:=ture`) raises and fails the
  launch, and a `params_file` or `robot_params` that does not exist raises (as this launch file
  already did; `~` is now expanded).
- The default `sites_dir` of the three nodes is `dharma_utils.io.SITES_DIR` (still
  `~/dharma/map`) instead of a constant of this package, so the stack names it in one place.

### Fixed

- `site_manager_node` publishes the map on the relative `map`, not the absolute `/map`: under a
  namespace it goes to `<namespace>/map`, so two robots no longer share one map topic.
- `config/mapping_params.yaml` keys each node section as `/**/<node_name>` instead of
  `<node_name>`. A plain node name matches only a node without namespace, so a node pushed into
  a namespace (`/robot1/grid_mapper_node`) silently ran on its declared defaults instead of the
  package's file. On Foxy, which matches only `/**` and a node's full name,
  `dharma_utils.ros.launch.parameters` hands each node its own copy of the file, keyed `/**`
  (needs dharma_utils #28); launch arguments are written under the node's full name in the
  pushed namespace, so they still win. Needs a dharma_console whose `node_key` reads
  `/**/<node_name>` as the section of `<node_name>`: an older menuconfig no longer finds these
  defaults.
- `package.xml` declares `python3-opencv` (`core/pgm.py` reads maps that are not PGM with
  OpenCV) and no longer declares `python3-scipy`, which nothing imports. `test/test_style.py`
  checks the manifest against the imports (`dharma_utils.testing.check_manifest`).
- Foxy: launch arguments win over `config/mapping_params.yaml` (Foxy's rcl applies entries under
  the node's name over the `/**` dict of the launch file); `dharma_utils.ros.launch.node_overrides`.
- No numpy 1.14 `invalid value` warnings for NaN points in the grid.
- Node test fixtures use `compat.init` / `compat.try_shutdown` and close each node once.

## [0.2.0] - 2026-10-23

### Added

- `route_recorder_node` (moved from dharma*odometry): `route/start`, `route/stop`,
  `route/mark_stop_point`, `route/saved`; routes in `<site>/routes/<date>*<time>.csv`.
- Jump gate: a pose jump holds integration until a scan agrees with the map again.
- Correction gate: scans while map->odom changes around them are skipped.
- Optional scan-to-map refinement of the TF pose (`refine.*`, off by default).
- Grid size cap `grid.max_size_m`; `MappingStatus.rejected`.
- Map pair kept as `map.pgm.bak` + `map.yaml.bak`; image size and CRC in the YAML.
- Typed, validated parameters (`grid.*`, `scan.*`, `gate.*`, `refine.*`) and the shared
  `robot.*` profile; launch arguments `robot_params`, `use_sim_time`, `log_level`.
- Unit tests for core, node tests for every service, style test, shared tooling and CI.

### Changed

- Package split into `core/` (pure), `utils/` and thin `DharmaNode` nodes.
- Height band above the floor from `robot.base_height`, self filter from the footprint.
- The grid belongs to one site: `grid_mapper/save|load` take site names, not paths.
- Continuing a site needs localization on its tags or a pose estimate (not `origin`).
- mapping/start checks every service before touching files; reset always archives.
- Site files are read tolerantly; problems are notes in `site/status`.
- `localization/status` is `LocalizationStatus`; `SiteStatus` reports routes.
- Nodes respawn in launch; empty launch arguments never override parameter files.
- Depends on dharma_utils; deps.repos at main.

### Fixed

- Scans integrated at the TF pose without any check (M1).
- Height band assumed a level map frame without saying so (O1).
- `mapping/save` writing another site's grid; a timed-out mapper stop counted as stopped (#4).
- Map pair not atomic, no backup, reset of the active site skipped the archive (#5).
- Corrupt site files crashing the site manager at every boot (#7).
- Unbounded grid growth on odometry jumps (#8).
- An `origin` localization at boot trusted as the frame of an existing site (#9).
- Launch defaults overriding the params file (#10).
- `~` not expanded in paths (#11).
- `grid_mapper/save|load` accepting any path (#12).
- Archives colliding within a second, nesting routes, made before preconditions (#13).
- Scans integrated during a map->odom correction (#14).
- Routes recorded while not localized; a non-atomic CSV kept in memory; file errors killing
  the recorder.

### Removed

- POIs and tours: `site/pois`, `site/tours`, `site/save_poi`, `site/delete_poi`,
  `site/save_tour`, `site/delete_tour`, `pois.json`, `tours.json`.
- `map_frame` / `base_frame` / `self_filter_*` parameters (from `robot.*`).
- ament_flake8 / pep257 / copyright tests and test_node_members.py.

## [0.1.1] - 2026-10-18

### Added

- CI builds and tests on ROS 2 Humble and Jazzy.
- `docs/` with a short overview.

## [0.1.0] - 2026-10-18

### Added

- Split out of Molly (with the Pashupati history it grew from) as part of the Dharma stack.

### Changed

- Packages renamed `molly_*` → `dharma_*`; default paths under `~/dharma` and `~/.dharma`.
