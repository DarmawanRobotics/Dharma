# Localization

`dharma_localization` puts the robot on a site's map and keeps it there: a gravity-aligned
bridge from the LiDAR-inertial odometry into the robot's TF tree, and a fiducial-anchored
SE(2) EKF over `map -> odom`.

![TF tree](../diagrams/svg/tf_tree.svg)

## The bridge

FAST-LIO publishes `camera_init -> body`: its IMU at the start and now. Localization adds two
static transforms, `odom -> camera_init = L · T_base_imu` and `body -> base_link = T_base_imu⁻¹`
(`T_base_imu` from the URDF, `L` the roll and pitch of the base measured by the IMU while the
robot stands still at the odometry start). So `odom` starts at `base_link`, with z up and x the
start heading, even when the robot started on a slope. After `odometry/restarted` it levels
again.

## The estimator

![Localization EKF](../diagrams/svg/localization_ekf.svg)

- **State:** `map -> odom` (x, y, yaw) with a 3×3 covariance.
- **Predict:** noise per metre travelled and per radian turned by the odometry
  (`estimator.sigma_xy_per_sqrt_m`, ...), so a robot standing still never grows uncertain.
- **Update:** a measurement of `map -> base_link` from a tag in view (noise growing with distance
  and view angle) or from scan matching. The innovation is on the robot pose, so a fix far from
  the odometry origin is judged by how far it moves the robot.
- **Gate:** automatic corrections pass a chi-square test on the innovation
  (`estimator.gate_confidence`, 0.99): the gate opens as uncertainty grows after a long drive and
  is tight right after a correction.
- **Explicit:** `localization/start` (a tag in view), a 2D Pose Estimate (`/initialpose`),
  `localization/assume_origin` and the robot resting on its charging pile
  ([On the dock](#on-the-dock)) set `map -> odom` directly, so a far but consistent tag still
  relocalizes after the robot was carried away.
- **Status:** `localization/status` is `NONE`, `LOCALIZED` or `UNCERTAIN` (sigma above
  `estimator.max_sigma_xy` or `max_sigma_yaw_deg`) with the source (`tag:<frame>`,
  `pose_estimate`, `origin`, `scan_match`, `dock`, `carried_over`), the sigmas and a message
  (what it waits for, why a correction was refused); `localization/pose` carries the pose with
  its covariance.

## Tags

A site's map frame is the frame its tags were recorded in: a tag in view puts the robot back on
that map wherever it starts. Any detector works that puts the tag frames under the camera optical
frame on TF. The example config folder turns them off (`fiducials: false` in `bringup.yaml`): a robot
with a camera and tags sets it to `true`. The bringup's detector (`fiducials_detector:=aruco`) is
dharma_perception's `aruco_detector_node` on the throttled camera: it detects only the tags the
active site declares on `site/tags`, that is every tag of the site's `tags.json` with an `id`, a
`family` (AprilTag or ArUco) and a `size` in metres. `fiducials_detector:=apriltag` starts
`apriltag_ros` instead, which reads its tag table only at start: it publishes no site frames
until the robot's `stack.yaml` sets the `apriltag` node's `tag.ids`, `tag.frames` and
`tag.sizes`, equal to the site's `tags.json` (the package defaults hold none). Both publish the
same tag frames (an AprilTag gets the frame apriltag_ros gives it), so a site's tags file works
with either.

```bash
ros2 service call /localization/load_tags dharma_interfaces/srv/LoadFile "{path: lobby/tags.json, create: true}"
ros2 service call /localization/start std_srvs/srv/Trigger          # localize from a tag in view
ros2 service call /localization/record_tags std_srvs/srv/Trigger    # add the visible tags (LOCALIZED only)
```

`record_tags` averages the visible tags' map poses over `tag.record_duration_sec`, refuses noisy
recordings and never records the tag the current `map -> odom` came from. The site manager loads
the active site's tags file for you ([Mapping and Sites](Mapping-and-Sites.md)).

## On the dock

A robot that docks itself (the S10's auto-charge) lies on its charging pile at the same spot
every time, so the pile is a map pose too: the site's **docked pose**, `<site>/dock_pose.json`
([Mapping and Sites](Mapping-and-Sites.md#the-docked-pose)). With `dock.enabled` (off by
default; the S10 profile turns it on) localization comes back by itself on the dock. It never
moves the robot.

- **Inputs.** The driver's `charge_state` (`dock.charge_state_topic` under the driver
  namespace, [Driver Contract](Driver-Contract.md#topics)), `site/status` (the active site and
  its docked pose) and the odometry. The robot **rests on the pile** while the word is
  `charging`, its publisher is alive and the odometry is fresh and has stayed within
  `dock.still_m` (2 cm) and `dock.still_deg` (1°) for `dock.settle_sec` (3 s); a nudge starts
  the settle again.
- **Fix.** Every settled rest localizes from the docked pose (source `dock`): always while
  `NONE`, and while localized when the correction is at most `dock.max_correction_m` (3 m) and
  `dock.max_correction_deg` (45°), or 3 sigma of the estimate when that is larger. Above
  `dock.warn_m` (10 cm) or `dock.warn_deg` (3°) a warning gives its size. The map frame, and with
  it the routes, the charging point and the tags, holds across reboots and driver restarts.
- **Record.** The first rest while `LOCALIZED`, at a site without a docked pose, records it
  (`dock.auto_record`). `localization/record_dock_pose` records it again on the pile (the app's
  `record_dock_pose`); `site/clear_dock_pose` forgets it (`clear_dock_pose`).
- **Nothing happens** while the word is `docking`, `undocking`, `error`, unknown or missing,
  without its publisher, with stale odometry, while the robot moves, with another site's docked
  pose, or before the site manager has handed over the site's tags file. A pose estimate,
  `localization/start` or `assume_origin` on the pile holds until the robot leaves the pile and
  docks again.
- **Refused.** A larger correction is refused once per rest with an error, and the status says
  `resting on a dock 4.20 m / 12.0 deg from lab's docked pose: not re-anchored (cable charging? another dock?): set a pose estimate, or reset to localize on the dock`.

With `assume_start_origin` the first odometry waits for `site/status` and the site's tags file
(without a deadline) and for the pile (at most `dock.start_wait_sec`, 15 s), then decides once:

| At start     | The site has a docked pose                    | It has none                                                   |
| ------------ | --------------------------------------------- | ------------------------------------------------------------- |
| on the pile  | localized from it (`dock`)                    | the map starts at the robot (`origin`); `0, 0, 0` is recorded |
| off the pile | `NONE` until it docks or gets a pose estimate | map = odom (`origin`), as without `dock.enabled`              |

The map starting at the robot puts `map -> base_link` at the identity (so `map -> odom` is the
inverse of `odom -> base_link`). Off the pile, a site with a docked pose says
`not localized: lab has a docked pose and the robot is not on its dock: dock it (the robot's dock command), or set a pose estimate`.

**A driver restart** (`odometry/restarted` after the odometry fell silent, odometry mode
`topic`) keeps the pose when the robot was localized and still before it (at most
`dock.carry_max_speed`, 0.3 m/s, and `dock.carry_max_turn_deg_s`, 15°/s) and the odometry came
back within `dock.carry_max_gap_sec` (30 s; `0`: off). The source is then `carried_over`, the
covariance grows by `dock.carry_sigma_xy` (10 cm) and `dock.carry_sigma_yaw_deg` (3°), a warning
is logged, and the next rest on the pile re-anchors it. Otherwise the restart resets as before and
the status says why, for example
`odometry restarted: localize again (not carried over: moving 0.62 m/s at the restart)`. A
restart of Dharma alone keeps nothing: the driver gives no odometry session to match.

**Cable charging.** A driver that also reports charging by cable as `charging` (the S10 does)
looks like the pile. A localized robot is protected by the correction limits, but one that is
not localized would be put on the docked pose: do not charge by cable away from the pile with
`dock.enabled`.

```bash
ros2 topic echo /localization/status                                   # source: dock, carried_over
ros2 service call /localization/record_dock_pose std_srvs/srv/Trigger  # on the pile, LOCALIZED
ros2 service call /site/clear_dock_pose std_srvs/srv/Trigger           # kept as dock_pose.json.bak
```

## Scan matching

With `scan_match.enabled` the node matches `/cloud_registered_body` against `/map` (correlative
matcher on a likelihood field) and feeds the result through the same gate. It is off by default.

## Tuning hints

- Drift too fast or too slow for the corrections: `estimator.sigma_xy_per_sqrt_m` and the yaw
  noise per metre / per radian (measure the odometry drift on a loop).
- Tags far away or seen at a grazing angle are ignored (`tag.max_distance_m`, 4 m;
  `tag.max_view_angle_deg`, 60°).
- `UNCERTAIN` too often: the sigma limits, or more tags on the route.
- Re-anchored again and again while lying on the pile (the odometry creeps while charging):
  `dock.still_m` and `dock.still_deg`.
