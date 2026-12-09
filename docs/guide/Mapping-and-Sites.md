# Mapping and Sites

A **site** is a place the robot works in: its occupancy map, its fiducial tags and its taught
routes, in one folder under `sites_dir`:

```
<sites_dir>/<site>/
├── map.yaml, map.pgm           occupancy map (map_server format, with size and CRC)
├── map.yaml.bak, map.pgm.bak   the previous map
├── tags.json                   fiducial tags: id, family, size, role, pose in the map frame
├── charging_point.json         the pose in front of the charging pile (mark_dock)
├── dock_pose.json              the docked pose: the robot's map pose resting on its pile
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

### Record a tag from the app

DharmaController records the tags one by one, by name, on the active site
([dharma_bridge](../../src/dharma/system/dharma_bridge/README.md#tags) has the commands; the
app's brief: [docs/briefs/tag-record.md](../briefs/tag-record.md)). Every tag is an AprilTag of
the family **tag36h11** (ids 0 to 586): print it with that family, and measure its size as the
edge of the black square.

1. Load the site and localize the robot (a tag that is already surveyed, the docked pose, or
   the start point).
2. Drive the robot so that a camera sees the new tag, at most 4 m away and not too oblique.
3. In the app enter the tag's **name** (as the operator calls it, e.g. `Lobby door`), its
   **id** and its **size** in metres, and mark the charger's tag as **dock**; then press
   record. The robot declares the tag in the site's `tags.json`, waits up to 10 s for it to show
   (`tag.record_wait_sec`), records it over 2 s and answers with its map pose.

If the recording fails (the tag is not in view, the robot is not localized or uncertain, the
detections spread too much), the tag stays declared but not surveyed and the app says why:
record it again. Recording the same name, id and size again surveys the tag anew; another id or
size for the same name asks for **replace**. A rename keeps the survey, another id or size
clears it.

A surveyed tag in view corrects the robot's position, so once it has done so it is not
recorded again (`circular`): its own pose would come back. To survey such a tag anew:

1. Record it with **replace** (the app asks before it sends `replace`): the robot clears the
   tag's pose, so it corrects nothing any more, and answers that it is localized from this tag.
2. Localize the robot again without it: on the dock, from another tag, or with a pose estimate.
3. Record it again (no **replace** needed now).

A tag whose pose no longer fits (the gate refuses it) has corrected nothing and is recorded
again at once.

A new tag's TF frame is `tag36h11:<id>`; the detector of `site/tags` (ArUco, the default) sees it
at once. `apriltag_ros` (`fiducials_detector:=apriltag`) reads no `site/tags` and ignores the
size entered in the app: without a tag table it names every tag `tag36h11:<id>` and estimates
each one with its single `size` (0.16 m by default), so a tag of another size is placed at a
wrong distance; with a table it publishes only the ids it lists, under the table's frames, read
at start. With apriltag_ros, record tags of that one size, or list each tag in its table under
frame `tag36h11:<id>` with the size entered in the app and restart it.

Each site has its own tags: they live in the site's `tags.json` with their names:

```json
{
  "tag36h11:5": {
    "name": "Lobby door",
    "id": 5,
    "family": "tag36h11",
    "size": 0.16,
    "role": "",
    "x": 3.2,
    "y": -1.4,
    "z": 0.9,
    "qx": 0.5,
    "qy": -0.5,
    "qz": 0.5,
    "qw": -0.5
  }
}
```

A tags file written by hand keeps working: its tags are named after their frames, and other
families stay usable (they are just not declared from the app). An entry with a pose only (a
file from before declarations, e.g. `"tag36h11:7": {"x": ..., "qw": ...}`) shows in the app with
id -1, no family and size 0; recording a tag with id 7 from the app declares that entry and keeps
its pose (**replace** clears it), also after a rename. Editing gives it a name or the dock role,
never an id or size (that would declare it half). The site manager and localization both rewrite
`tags.json`: each holds a lock on the site directory from its read to its write, and a recording
writes a pose only for a tag the file still holds as it was when the recording started, so a tag
deleted or changed meanwhile does not come back.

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
a pose in the map frame. On a site without tags that localizes with `assume_start_origin` the
map starts where the robot boots: without a docked pose the point holds only while the robot
boots at the same place (mark it again after a boot elsewhere or `assume_origin`); with one
([The docked pose](#the-docked-pose)) the frame comes back whenever the robot rests on its pile.

## The docked pose

The docked pose is the robot's map pose while it lies on its charging pile (the charging point
is the pose in front of it). The site manager keeps it in `<site>/dock_pose.json` (`x`, `y`,
`yaw`, `frame: map`, `marked`) and publishes it in `site/status`. With `dock.enabled` (the S10
profile) localization records it the first time the robot rests on the pile localized, and
localizes from it whenever the robot rests there again
([Localization](Localization.md#on-the-dock)): the map frame, the routes and the charging point
then hold across reboots and driver restarts.

```bash
ros2 service call /localization/record_dock_pose std_srvs/srv/Trigger  # on the pile, localized
ros2 service call /site/set_dock_pose dharma_interfaces/srv/SetDockPose \
  "{site: lab, x: 0.0, y: 0.0, yaw: 0.0}"                              # by hand: map frame, m, rad
ros2 service call /site/clear_dock_pose std_srvs/srv/Trigger           # kept as dock_pose.json.bak
```

- **The first time.** Localize, drive in front of the pile, **Mark dock**, dock: the docked pose
  is recorded by itself when the estimate is tight enough (`dock.record_max_sigma_xy`, 10 cm;
  `dock.record_max_sigma_yaw_deg`, 3°) and not the cleared docked pose itself or a pose carried
  over a driver restart; else a warning says why, and a pose estimate on the pile records it.
  Started on the pile at a new site (no map, routes, surveyed tags or charging point yet), the
  map starts there and `0, 0, 0` is recorded.
- **A site without a pile.** Not every site has one: a site mapped from its start point keeps
  it. Started on a pile while such a site (a map, routes, tags or a charging point, no docked
  pose) is loaded, the robot is not localized and records nothing; a pose estimate (or a tag)
  localizes it, and a rest on the pile then records the docked pose.
- **A frame from before.** A site whose routes or charging point date from another frame (a boot
  elsewhere) gets its docked pose in the current frame at its first docking. Localize it in its
  own frame first (a tag, a pose estimate, a boot at its start point), or clear the docked pose
  later, localize and record it again. A frame that was started on the pile by hand (a pose
  estimate of `0, 0, 0` while the robot lay there) is kept by seeding the docked pose with
  `0, 0, 0` (`site/set_dock_pose` above).
- **A new frame.** `assume_origin` (also a site switch whose robot was switched on at the start
  point) makes a frame on purpose: the next docking moves the robot back onto the docked pose,
  with a warning, or refuses beyond `dock.max_correction_m`. To start a new frame, clear the
  docked pose too.
- `site/set_dock_pose` is refused for another site than the active one; a file written by hand
  (`{"x": 0.0, "y": 0.0, "yaw": 0.0, "frame": "map"}`) is read the same. A mapping reset archives
  it with the map: the next docking records a new one in the new frame.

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

## From the app

DharmaController does all of this on its **Sites & routes** page, with a bridge that offers
`list_sites` ([dharma_bridge](../../src/dharma/system/dharma_bridge/README.md#sites) has the
commands and their answers). Every site is listed with its routes, whether it has a map and a
charging point; the active site comes first. One site per mall: a route belongs to the site it
was taught in.

- **Add a site.** Give it a name (`a-z`, `0-9`, `_` and `-`, up to 48) and start mapping
  (`mapping_start`): the new site becomes the active site and is mapped from where the robot
  stands. Drive slowly through the whole site in REMOTE; the drive screen shows the mapped area
  and the scans. Save on the way (`mapping_save`) and finish with a save (`mapping_stop`);
  stopping without a save loses the map since the last save. Then record the tags
  ([from the app](#record-a-tag-from-the-app)) and teach the routes, as above.
- **Switch sites.** Use another site (`load_site`): localization restarts with its map, tags and
  charging point. The app asks whether the robot was switched on at the site's start point. On
  a site without tags that localizes from where the robot boots (the S10's
  `assume_start_origin`), answer yes only when it was: the robot is then localized there
  (`localization/assume_origin`). Otherwise localize from a tag. The route the robot holds is of
  the old site (or a docking path): Start and Resume are refused
  (`the loaded route is not of <site>: load one of its routes first`) until a route of the new
  site is loaded, also when you come back to a site you used before, and after mapping a site
  again from the start.
- **Continue or redo a map.** The active site's map can be continued (on the S10 only in the
  same run), or mapped again from the start: that archives the map, the tags, the charging point
  and all the routes of the site into `backup-<time>/`, and its routes are taught again.
- **Rename or delete** a site that is not the active one. A deleted site moves into the robot's
  trash, `<sites_dir>/.deleted/<site>` (`<site>-1`, `<site>-2`, ... when the name is taken): the
  app never lists it again and cannot bring it back.
- **Routes of another site** can be looked at (the list and a preview), but not loaded, renamed
  or deleted: use that site first.

To restore a deleted site, move it back by hand on the robot computer, under a name no site has:

```bash
mv ~/dharma/map/.deleted/lobby ~/dharma/map/lobby
```

The robot refuses to switch, map, rename or delete a site while it is busy, and says why in one
line: a route runs or is paused, a route is being recorded, it docks (from setting off to the
charging point until it has left the dock again, on the dock too) or its charge task runs, a
site is being mapped, another site change runs, or tags are being recorded. Finish or stop that
first. STOP (the e-stop) and driving in REMOTE are never blocked, nor are saving and stopping a
map; not being localized blocks nothing. While a site change runs, routes are neither loaded,
renamed nor deleted. If the connection drops in the middle of a site change, the robot finishes
it; the next site change is possible as soon as it has ended.
