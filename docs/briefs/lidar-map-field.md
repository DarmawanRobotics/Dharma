# Brief for DharmaController: map, live LiDAR and protective field together

The operator should see three things in one view: the surroundings as a **map** (built from
FAST-LIO's registered clouds), the **live LiDAR scan** (as today), and the **protective field**
(its zones as the controller uses them now, and what blocks it), so it is clear why the robot
slows down or stops. dharma_bridge now sends two new streams for this, next to the live scan.
Details: Dharma repo, `src/dharma/system/dharma_bridge/README.md` (Streams) and
`src/dharma/navigation/dharma_control/README.md` (Field view), branch `feat/bridge-map-field`.

## What is offered

The welcome (`C_SO_NA_1` confirmation) has a new list `layers`: the layers this robot has.

| `layers` entry | Stream                    | Offered when                                        |
| -------------- | ------------------------- | --------------------------------------------------- |
| `lidar`        | `M_LS_NA_1` (3), as today | the bridge has a lidar topic (always on the S10)    |
| `map`          | `M_LM_NA_1` (5), new      | the odometry is FAST-LIO (the S10 since 2026-12-09) |
| `field`        | `M_FV_NA_1` (6), new      | always (control_mux_node publishes it)              |

Hide the toggle of a layer that is not listed. An older bridge sends no `layers`: show the live
scan as today and no map or field toggle.

## Switching layers

Like the scan: the session open's `streams` and the stream selection (`C_SS_NA_1`) take two
new booleans, `map` and `field`, next to `camera`, `lidar` and `video`. A key that is left out
keeps its value. Example: `{"lidar": true, "map": true, "field": true}`.

- Suggested UI: three toggles on the map view, **Peta** (map), **LiDAR** (live scan),
  **Field**, all on by default. Remember them per robot.
- Switch a layer off (`false`) when its view is not on screen (another tab, the app in the
  background): the robot then stops subscribing and computing it. A session that ends switches
  everything off on the robot by itself.
- A new session wants nothing until it asks: send them in the session open.

## Frames

The same as today: the robot state's `pose` is `[x, y, yaw]` of the robot in the **map** frame;
the live scan's points are in the **robot** frame (x ahead, y left, z up).

- **Map points are in the map frame**, like `pose`: draw them with the same `toScreen(x, y)` as
  the route and the trail. They need no pose.
- **Field geometry is in the robot frame**, like the live scan: draw it with the newest `pose`
  (the same affine map as the scan points).
- Not localized (no `pose`): no map is sent (the robot has nothing to place it in); the field
  view still comes, draw it robot-centric like the scan (`_robotCentric`).

## Map: `M_LM_NA_1` (type 5)

- **Payload:** like the lidar scan, `int16` x, y, z in **centimetres**, little-endian, 6 bytes a
  point, no header, in the **map frame**. Segmented like every stream (`frame`, `index`,
  `count`); a frame is usable only whole.
- **Each frame is the whole map.** Replace the map you show with it; do not accumulate.
  An **empty frame** (0 bytes) clears the map (the odometry restarted).
- **Rate and size:** every 2 s while the map changes, every 10 s while it does not; at most
  12000 points = 72 KB = 60 segments (typically less). A lost segment loses that frame only:
  keep showing the previous map.
- **What it is:** the voxel centres (0.25 m) of FAST-LIO's registered scans, 0.1 m to 2.0 m above
  the floor (no floor, no ceiling: walls, racks, people who stood still), within 40 m of the
  robot (the nearest 12000). Older parts farther away fall out of it as the robot moves on. It is
  built only while a session wants `map` and kept on the robot until the odometry restarts, so
  switching the layer off and on again keeps what was built.
- **Re-anchoring:** when localization or a dock moves `map -> odom`, the next frame (within
  2 s) comes in the corrected place and matches the corrected `pose`. Replace, never blend.

## Field: `M_FV_NA_1` (type 6)

- **Payload:** one JSON object (UTF-8), segmented like the route. 2 Hz, typically 1 to 6 KB
  (the S10's 360 safety sectors), at most 64 KB. Robot frame, metres, angles in radians.

```json
{
  "t": "field",
  "state": "limited",
  "speed": 0.6,
  "heading": 0.0,
  "stop": 0.3,
  "limited": 1.22,
  "stop_zone": [
    [-0.4, -0.38],
    [0.7, -0.38],
    [0.7, 0.38],
    [-0.4, 0.38]
  ],
  "limited_zone": [
    [-0.4, -0.38],
    [1.62, -0.38],
    [1.62, 0.38],
    [-0.4, 0.38]
  ],
  "points": [
    [1.5, 0.1, 1],
    [3.0, 1.0, 0]
  ],
  "blind": [],
  "sector": 0.0175
}
```

| Key            | Meaning                                                                                                              |
| -------------- | -------------------------------------------------------------------------------------------------------------------- |
| `state`        | what the field does now: `off`, `clear`, `limited`, `stop`, `stale`, `blind` (as `control/status`)                   |
| `speed`        | the commanded speed (m/s) the zones are drawn for; 0 while standing                                                  |
| `heading`      | direction of the commanded motion in the robot frame (rad); `null` while standing or turning in place                |
| `stop`         | distance (m) beyond the body: an obstacle closer than this along the motion **stops** the robot                      |
| `limited`      | distance (m) beyond the body: an obstacle closer than this **slows** the commanded speed (grows with speed)          |
| `stop_zone`    | polygon `[[x, y], ...]`, counter-clockwise, closed implicitly: the body swept `stop` along `heading`                 |
| `limited_zone` | the same, swept `limited`; contains `stop_zone`. Standing still: both are the body grown all around                  |
| `points`       | the safety scan's nearest obstacle per sector, `[x, y, level]`: 2 in the stop zone, 1 in the limited zone, 0 outside |
| `blind`        | centre angles (rad) of the sectors without data (a LiDAR blocked or silent)                                          |
| `sector`       | width (rad) of one sector                                                                                            |

The zones include the robot's own body (the swept shape starts at its rear edge). While the
robot turns, the points in the circle the body sweeps are at least level 1. The field also
checks curves and turns as a whole, so `state` can be `limited` with no point at level 1: then
say what `state` says and colour the points you have.

## Colours (suggestion)

| Element                  | Colour                                                                                              |
| ------------------------ | --------------------------------------------------------------------------------------------------- |
| map points               | grey (e.g. `#9AA0A6` at 50 % alpha), small (2 px), under everything; optionally lighter with height |
| live scan                | bright, as today (the scan colour modes stay), above the map                                        |
| `limited_zone`           | translucent yellow (`#F6C343`, fill 15 %, stroke 60 %)                                              |
| `stop_zone`              | translucent red (`#E5484D`, fill 20 %, stroke 70 %)                                                 |
| both zones while `clear` | translucent green (`#30A46C`, fill 10 %, stroke 40 %): the path is free                             |
| points of level 2        | red, larger (5 px) with a halo: **these stop the robot**                                            |
| points of level 1        | amber/yellow (4 px): these slow it down                                                             |
| points of level 0        | not drawn (the live scan shows them)                                                                |
| blind sectors            | red hatched wedges from the body out to about 1.5 m, angle `blind[i] ± sector / 2`                  |

Draw order: map, live scan, zones, level 1 and 2 points, the robot on top.

## What the operator sees, by `state`

The robot state's `field` word stays the badge (as today); the field view draws why.

| `state`   | Zones                    | Points          | Banner (suggestion)                                                                                                                     |
| --------- | ------------------------ | --------------- | --------------------------------------------------------------------------------------------------------------------------------------- |
| `clear`   | green                    | none coloured   | none                                                                                                                                    |
| `limited` | yellow / red             | amber (and red) | "Melambat: ada halangan di depan"                                                                                                       |
| `stop`    | red stop zone emphasised | red             | "Berhenti: halangan di zona stop" (the red points are what blocks)                                                                      |
| `blind`   | as above                 | as above        | "Sensor tidak melihat sebagian arah": show the blind wedges; the robot does not move into them (AUTO), creeps at most 0.15 m/s (REMOTE) |
| `stale`   | none (empty lists)       | none            | "Tidak ada data safety scan: robot berhenti" (AUTO and REMOTE with obstacle avoidance on do not move)                                   |
| `off`     | none (empty lists)       | all level 0     | "Field mati: hindari halangan sendiri" (REMOTE obstacle avoidance switched off, `remote_avoidance`)                                     |

- While the robot's own charge program runs, the state's `field` is `off` (as today) although the
  view may still show zones: show "Charging" and hide the zones then.
- The field view says `blind`; the robot state still sends a blind field as `stale` for older
  apps. Prefer the view's word when a view arrived in the last 2 s.

## Layer state in the robot state

The robot state (`M_RS_NA_1`) has a new object `layers`:

```json
"layers": {
  "lidar": {"state": "ok"},
  "map": {"state": "waiting", "points": 0, "voxel": 0.25, "reason": "no map -> odom yet: ..."},
  "field": {"state": "ok"}
}
```

`state` is `off` (not wanted), `ok` (sent lately), `waiting` (wanted, nothing to send yet) or
`unavailable` (this robot has no such layer). The map adds `points` (voxels kept), `voxel` (m)
and, while waiting or unavailable, `reason` (English, one line): e.g. no registered cloud yet,
a missing TF, not localized, the odometry restarted. Show `waiting` and `unavailable` as a
small note on the map toggle ("Peta belum tersedia: belum terlokalisasi"), never as an error.

With odometry `method: external` (no FAST-LIO) the welcome has no `map` and the state says
`"map": {"state": "unavailable", "reason": "no registered cloud: ..."}`: hide the Peta toggle.

## Wi-Fi budget (defaults)

| Layer      | Rate                       | Size                     | Average        |
| ---------- | -------------------------- | ------------------------ | -------------- |
| live scan  | 5 Hz                       | up to 9 KB (1500 points) | about 45 KB/s  |
| map        | every 2 s (10 s unchanged) | up to 72 KB              | up to 36 KB/s  |
| field view | 2 Hz                       | 1 to 6 KB                | up to 12 KB/s  |
| total      |                            |                          | under 100 KB/s |

Every stream segment is sent best effort behind the state and the commands (DSCP 0), as today.

## Test on the robot

1. Connect, all three toggles on: grey map builds up within seconds as the robot moves; the live
   scan lies on top of it.
2. Drive towards a wall in REMOTE: the yellow zone reaches it first (amber points), then the
   red zone (red points) and the robot stops; the state's `field` says `limited`, then `stop`.
3. Stand still: green rings around the body; put a foot next to the robot: red point in the ring.
4. Re-localize (or dock): the map jumps once with the robot and stays aligned.
5. Switch a toggle off: that stream stops within a second (`layers.<name>.state` is `off`).
