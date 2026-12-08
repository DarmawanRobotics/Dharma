# Mapping and Sites

A **site** is a place the robot works in: its occupancy map, its fiducial tags and its taught
routes, in one folder under `sites_dir`:

```
<sites_dir>/<site>/
├── map.yaml, map.pgm           occupancy map (map_server format, with size and CRC)
├── map.yaml.bak, map.pgm.bak   the previous map
├── tags.json                   fiducial tags: id, family, size, role, pose in the map frame
├── routes/<date>_<time>.csv    taught routes (x, y, yaw_deg, dwell_sec > 0: stop point)
├── routes/.deleted/            routes the handheld deleted (dharma_bridge delete_route)
└── backup-<time>/              what a mapping reset archived
```

`sites_dir` is `~/dharma/map` unless the launch argument `sites_dir` (or a set `SITES_DIR`) names
another; the boot service sets none, so a hand launch and the service use the same directory. The
simulator keeps its own scratch directory.

Site names are `a-z`, `0-9`, `_` and `-` (up to 48). Every path is derived from `sites_dir` and
a site name, never taken from a request. Maps are written crash safe (temporary directory, fsync,
rename; a torn pair is refused on load and the `.bak` pair is used).

## Nodes

| Node                  | Role                                                                                   |
| --------------------- | -------------------------------------------------------------------------------------- |
| `site_manager_node`   | the active site, the only publisher of `/map`; loads the site's tags into localization |
| `grid_mapper_node`    | log-odds occupancy grid of one site from `/cloud_registered_body` while mapping        |
| `route_recorder_node` | teaches a route: samples `map -> base_link` while localized into the site's `routes/`  |

## Map a new site

```bash
ros2 launch dharma_bringup robot.launch.py config:=<folder> site:=lobby start_mapping:=true
# or, with the stack running:
ros2 service call /mapping/start dharma_interfaces/srv/StartMapping "{site: lobby, reset: false}"
```

Drive the robot slowly through the site (REMOTE mode), then:

```bash
ros2 service call /mapping/save std_srvs/srv/Trigger
ros2 service call /mapping/stop std_srvs/srv/Trigger
```

- **Frames.** A new site is mapped in the current map frame, or with the current pose as origin
  when not localized. Continuing a site that has a map or tags needs the robot localized in
  _its_ frame (on one of its tags or by a pose estimate on its map).
- **Scans** between `scan.height_min` and `scan.height_max` above the floor (in the leveled map
  frame, so the band holds while a legged body pitches), minus the footprint.
- **Gates.** Scans taken while `map -> odom` changes are skipped; a pose jump beyond
  `gate.max_jump_m` holds integration until a scan agrees with the map again.
- No loop closure: large sites accumulate error between tags. Put tags along long loops.

## Record the tags

Tags anchor the site's frame. With the map saved and the robot localized, stand in front of each
tag and record it:

```bash
ros2 service call /localization/record_tags std_srvs/srv/Trigger
```

The charger's tag carries `"role": "dock"` in `tags.json` (the other tags have no role or `""`);
docking takes its dock from that tag ([Navigation](Navigation.md)). Give the dock tag of every
existing site that role by hand, once: a site without exactly one dock tag refuses
`docking/dock`. Recording keeps the role, as it keeps every key that is not a pose:

```json
{
  "charging_dock": {
    "id": 4,
    "family": "tag36h11",
    "size": 0.15,
    "role": "dock",
    "x": -9.6,
    "y": 0.0,
    "z": 0.4,
    "qx": 0.0,
    "qy": 0.0,
    "qz": 0.0,
    "qw": 1.0
  }
}
```

## Mark the charging point

A robot that docks itself (the S10's auto-charge) docks at the site's charging point
([Navigation](Navigation.md#docking-at-a-charging-point)): the pose in front of the charger
from which its own program finds the pile. Drive it there, facing the way the program expects,
with the robot localized, and press **Mark dock** in the app (`mark_dock`), or:

```bash
ros2 service call /site/set_charging_point dharma_interfaces/srv/SetChargingPoint \
  "{x: 1.2, y: -0.4, yaw: 1.5708}"                                  # map frame, m and rad
```

The site manager writes `<site>/charging_point.json` (`x`, `y`, `yaw`, `frame: map`, `marked`)
and publishes it in `site/status`. Marking again replaces it; a mapping reset archives it with
the map, because a new map has a new frame. The app's `mark_dock` is refused while docking
reports the robot on or at the dock (its program runs, docked, leaving, or a `charge_state`
other than `idle`): the point is in front of the dock, not on it. Like the routes, the point is
a pose in the map frame: on a site without tags that localizes with `assume_start_origin` the
map starts where the robot boots, so the point holds only while the robot boots at the same
place (mark it again after a boot elsewhere or `assume_origin`).

## Teach a route

```bash
ros2 service call /route/start std_srvs/srv/Trigger                  # refused unless LOCALIZED
ros2 service call /route/mark_stop_point dharma_interfaces/srv/MarkStopPoint "{dwell_sec: 5.0}"
ros2 service call /route/stop std_srvs/srv/Trigger                   # route/saved: the path
```

Drive the route; mark stop points where the robot should wait. The Mission panel in RViz has the
same buttons. Load it later with `navigation/load_path` ([Navigation](Navigation.md)). The
handheld can give a route another name, `a-z`, `0-9`, `_` and `-` (up to 48), that no other file
holds (dharma_bridge `rename_route`).

## Switch sites

```bash
ros2 service call /site/list dharma_interfaces/srv/ListSites
ros2 service call /site/load dharma_interfaces/srv/LoadSite "{site: lobby}"   # resets localization
```

`site/status` reports the site, whether it has a map, the number of tags and routes, and notes
about broken files (never a crash).
