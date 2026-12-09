<div align="center">

# dharma_mapping

**Occupancy maps recorded from LiDAR-inertial odometry, sites (one directory per mapped place
with its map, the fiducials that anchor it and its routes) and route teaching.**

[![CI](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Sites](#sites) · [Nodes](#nodes) · [Mapping](#mapping) · [Launch](#launch) · [Build](#build)

</div>

---

## Sites

```
<sites_dir>/<site>/
├── map.yaml, map.pgm           occupancy map (map_server format)
├── map.yaml.bak, map.pgm.bak   the previous map (a loadable pair)
├── tags.json                   declared tags (id, family, size, role) and their map poses
├── charging_point.json         where docking_node docks without a tag (x, y, yaw in the map)
├── dock_pose.json              the robot's map pose resting on its charging pile (x, y, yaw)
├── routes/<date>_<time>.csv    taught routes (x, y, yaw_deg, dwell_sec > 0: stop point)
└── backup-<time>[-n]/          what a mapping reset archived (tag declarations stay)
```

A site's map frame is the frame its fiducials were recorded in. Site names are
`^[a-z0-9][a-z0-9_-]{0,47}$`; every path is derived from `sites_dir` and a site name, never taken
from a request. The map pair is written crash safe (temporary directory, fsync, rename; the YAML
records the image size and CRC so a torn pair is refused on load and the `.bak` pair is used).
Broken site files are notes in `site/status`, never a crash.

`tags.json` is keyed by TF frame. Each entry declares `id`, `family` (a neutral name such as
`tag36h11` or `aruco_4x4_50`), `size` (m, edge of the black square) and `role` (empty or `dock`);
the pose keys (`x`, `y`, `z`, `qx`, `qy`, `qz`, `qw`) follow once `localization/record_tags` has
surveyed the tag. `site_manager_node` publishes the declarations of the active site latched on
`site/tags`, surveyed or not, and republishes when the site or the file changes (checked every
`refresh_sec`). A tag without `id`, `family` or `size`, two tags with the same family and id, and
an unknown family or role are warnings in the log and notes in `site/status`, when the site loads
and whenever they change while it is active. A file that cannot be read while the site is active
(for example an editor saving in place) keeps the last declarations on `site/tags`. A site
written before declarations existed needs one edit per tag. A tag whose id is above 2147483647
(int32) or whose size is beyond float32 is a note and is left out of `site/tags`. A mapping reset
archives the tag poses and keeps the declarations in `tags.json`.

The operator declares tags by name from the app (dharma_bridge's `record_tag`, `edit_tag`,
`delete_tag`) through `site/declare_tag`, `site/edit_tag` and `site/delete_tag`
(`dharma_interfaces/SetTag`, dharma_utils `io.tag_catalog`). Such a tag is AprilTag `tag36h11`
(ids 0..586, size 0.01..2.0 m) and carries a `name` in `tags.json` (1-48 characters, unique in
the site; a tag without one goes by its frame); a new one gets the TF frame `tag36h11:<id>`, the
frame apriltag_ros gives a tag without a table. `declare_tag` keeps a tag of the same name, id
and size (and its pose; `set_role` changes its role), and refuses another id or size for the name
unless `replace` is set, which declares it anew without a pose (also with the same id and size:
a surveyed tag that localizes the robot is surveyed anew that way). A pose without declaration
under `tag36h11:<id>` (a file from before declarations) becomes the tag declared with that id,
its pose kept (`replace`: cleared), also after a rename; `edit_tag` gives such an entry a name or
role but no id, size or family. `edit_tag` renames (the pose stays) or changes the id, size
or family (`tag36h11` only; the pose is cleared, and a frame named after its id follows the new
id). An id, a name, a frame and the dock role belong to one tag of the site, and a name is never
the frame of another tag; a `tags.json` with problems is left untouched. The site manager reads,
changes and writes the file (atomically, `.bak` kept) under dharma_utils `io.locked`, the lock
localization holds while it saves a recording, then publishes `site/tags` at once and hands the
file to localization again (`localization/load_tags`); each answer carries the active `site` and
the tag as `SiteTag`.
`site/tags` gives each tag its `name`, and `surveyed` with the map pose `x`, `y`, `z` and `yaw`
(the way the printed tag faces: its z axis in the floor plane, its x axis when it lies flat).

`charging_point.json` (`{"x", "y", "yaw", "frame": "map", "marked"}`, metres and radians) is
the pose in front of the charger from which a robot that docks itself starts its own charging
program (docking_node, `mode` `auto` or `charging_point`). `site/set_charging_point` (the app's
`mark_dock`) writes it, atomically with a `.bak`, refused with a one-line reason when no site is
loaded, while localization is not localized or for a non-finite value. `site/status` carries it
(`has_charging_point`, `charging_x`, `charging_y`, `charging_yaw`); the file is followed like
`tags.json` (an edit or a removal is published within `refresh_sec`, a broken file is a note in
`site/status` and no point). A mapping reset archives it with the map: a new map has a new frame.

`dock_pose.json` (the same keys) is the site's docked pose: the robot's map pose while it rests
on its charging pile (the charging point is the pose in front of the pile). dharma_localization
with `dock.enabled` records it the first time the robot rests on the pile localized, and takes
it as a measurement whenever the robot rests there again. `site/set_dock_pose` (`SetDockPose`:
site, x, y, yaw) writes it, atomically with a `.bak`, refused when no site is loaded, for another
site than the active one (`the docked pose is for hall, the active site is lab`) and for a
non-finite value; it does not check localization (localization judges a record itself).
`site/clear_dock_pose` moves it to `dock_pose.json.bak`. `site/status` carries it
(`has_dock_pose`, `dock_x`, `dock_y`, `dock_yaw`), the file is followed like
`charging_point.json` (written by hand without `marked`, it is read the same), and a mapping
reset archives it with the map and its `.bak`.

## Nodes

| Node                  | Role                                                                                                                  |
| --------------------- | --------------------------------------------------------------------------------------------------------------------- |
| `grid_mapper_node`    | log-odds occupancy grid of one site from the PointCloud2 on `cloud_topic` while mapping                               |
| `site_manager_node`   | the active site and its files, the only publisher of `map`; hands localization the site's tags file; mapping sessions |
| `route_recorder_node` | teach a route: samples map->base (`localization/pose`) while localized into the active site's `routes/`               |

`route_recorder_node` reads the robot pose from `localization/pose` (published at the
localization's `pose_hz`, 10 Hz by default) and subscribes it only while it records: idle, it
listens to nothing but the site and localization status, and it never listens to `/tf`. A pose
older than `max_tf_age_sec` (or ahead of the clock), or in another frame than `robot.frames.map`,
gives no waypoint; recording without any pose for a second logs a warning (localization with
`pose_hz` 0 publishes none). The route recorder and `grid_mapper_node` spin on rclpy's events
executor where rclpy has one (Jazzy; `DHARMA_EVENTS_EXECUTOR=0` turns it off, see dharma_utils).

`cloud_topic` has no default: the product's params file names the deskewed scan (for example
`/cloud_registered_body` with FAST-LIO). While it is empty, blank or not a valid topic name,
`grid_mapper/start` fails with a message that names the parameter and the node logs the same
error at start; saving, loading and the other nodes work as before.

<details>
<summary><b>Topics and services</b></summary>

| Interface                      | Type                              |                                                    |
| ------------------------------ | --------------------------------- | -------------------------------------------------- |
| `map`                          | `nav_msgs/OccupancyGrid`, latched | the site map, or the live grid while mapping       |
| `mapping/grid`                 | `nav_msgs/OccupancyGrid`, latched | the live grid                                      |
| `mapping/status`               | `MappingStatus`, latched          | scans, `rejected` (jumps, corrections), area       |
| `site/status`                  | `SiteStatus`, latched             | site, sites, has_map, mapping, tags, routes, notes |
| `site/set_charging_point`      | `SetChargingPoint`                | the site's charging point, while localized         |
| `site/set_dock_pose`           | `SetDockPose`                     | the docked pose of the active site                 |
| `site/clear_dock_pose`         | `std_srvs/Trigger`                | forget it (kept as `dock_pose.json.bak`)           |
| `site/tags`                    | `SiteTags`, latched               | every tag the active site declares, its map pose   |
| `site/declare_tag`             | `SetTag`                          | add a tag36h11 tag by name, or keep it             |
| `site/edit_tag`                | `SetTag`                          | rename it, change its id, size or role             |
| `site/delete_tag`              | `SetTag`                          | remove it                                          |
| `route/saved`                  | `std_msgs/String`                 | path of a saved route                              |
| `site/list`, `site/load`       | `ListSites`, `LoadSite`           | another site resets localization                   |
| `mapping/start`                | `StartMapping`                    | `reset`: archive the old site, start over          |
| `mapping/stop`, `mapping/save` | `std_srvs/Trigger`                | a stop the mapper does not confirm is a failure    |
| `route/start`, `route/stop`    | `std_srvs/Trigger`                | start refused unless `LOCALIZED`; stop saves       |
| `route/mark_stop_point`        | `MarkStopPoint`                   | the current pose waits `dwell_sec`                 |

Used: `localization/status`, `localization/pose` (while recording a route),
`localization/load_tags` (a path inside `sites_dir`),
`localization/start`, `localization/reset`, `localization/assume_origin`. Internal:
`grid_mapper/start|stop|save|load` (site names only). Parameters:
[config/mapping_params.yaml](config/mapping_params.yaml) and the descriptors
(`ros2 param describe`); robot geometry and frames from the shared `robot.*` profile. Each
section of that file is keyed `/**/<node_name>` (for example `/**/grid_mapper_node`), so it
applies to the node under any namespace.
Names are relative: under a namespace the map is `<namespace>/map` (RViz, which listens on
`/map`, needs a remap).

</details>

## Mapping

- **Frames.** `mapping/start` on a new site (or with `reset`) maps in the current map frame, or
  takes the current pose as origin when not localized. Continuing a site that has a map or tags
  needs the robot localized in _its_ frame: on one of its tags, by a pose estimate on its map or
  on its charging pile (`dock`); an `origin` localization at boot and a pose `carried_over` an
  odometry restart do not count, and `localization/start` must find a tag first.
- **Which scans.** Points between `scan.height_min` and `scan.height_max` above the floor,
  measured in the map frame (floor = base_link minus `robot.base_height`; localization levels
  odom with the IMU, so the band holds while the body pitches), minus the robot footprint. Scans
  taken while map->odom changes (a correction in flight) are skipped; a pose jump beyond
  `gate.max_jump_m` + max speed \* dt holds integration until a scan agrees with the map again.
  The grid never grows beyond `grid.max_size_m` per side.
- **Poses.** Scans are integrated at the TF pose. `refine.enabled` matches each scan on the
  current grid first (gated on score and ambiguity); it is off by default: it sharpens walls
  under small pose errors, but its ambiguity gate separates a corridor from a room only by a
  factor of two. There is no loop closure: a pose graph over scan matches is future work.

The Dharma console's menuconfig ([dharma_console](../../system/dharma_console))
lists these parameters, typed and checked (`console.py`, entry point `dharma.console`).

## Launch

```bash
ros2 launch dharma_mapping mapping.launch.py sites_dir:=~/maps robot_params:=robot.yaml
ros2 service call /mapping/start dharma_interfaces/srv/StartMapping "{site: lobby, reset: true}"
ros2 service call /mapping/save std_srvs/srv/Trigger
ros2 service call /mapping/stop std_srvs/srv/Trigger
ros2 service call /route/start std_srvs/srv/Trigger
ros2 service call /route/mark_stop_point dharma_interfaces/srv/MarkStopPoint "{dwell_sec: 5.0}"
ros2 service call /route/stop std_srvs/srv/Trigger
```

Arguments: `params_file`, `robot_params`, `use_sim_time`, `log_level`, `sites_dir`, `site`,
`start_mapping`. Empty arguments never override a value from a params file. `use_sim_time` and
`start_mapping` take `true`, `1`, `yes`, `on` or `false`, `0`, `no`, `off`; any other word fails
the launch, and so does a `params_file` or `robot_params` that does not exist. The nodes respawn
after a crash (Humble and Jazzy; Foxy's launch cannot). The nodes take the namespace pushed
around the launch (`PushRosNamespace`). Foxy matches only `/**` and a node's full name, so there
the launch hands each node its own copy, keyed `/**`, of every parameter file with a `/**`
section (`config/mapping_params.yaml` among them), with the values Humble and Jazzy would give
it; a launch argument still wins over it. To change a value of a node section in `params_file`, write it under
`/**/<node_name>` (`/**/site_manager_node`) or under the node's full name
(`/robot1/site_manager_node`); on Foxy a full-name section wins over every `/**/<node_name>`
section whatever the file order. A plain `<node_name>` section matches only a node at the root:
under a namespace it is silently ignored.

## Build

Needs [`dharma_utils`](../../core/dharma_utils) and
[`dharma_interfaces`](../../core/dharma_interfaces), in the same workspace.

```bash
cd Dharma                          # the hub workspace: the stack is in src/dharma
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to dharma_mapping
colcon test --packages-select dharma_mapping && colcon test-result --verbose
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one folder per part in the hub:
[utils](../../core/dharma_utils) ·
[interfaces](../../core/dharma_interfaces) ·
[odometry](../dharma_odometry) ·
[localization](../dharma_localization) ·
[perception](../../perception/dharma_perception) ·
**mapping** ·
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
and passes its robot and site values in its own parameter files, on top of the package defaults
in `config/`. Releases follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_mapping is released under the [Apache License 2.0](LICENSE).
