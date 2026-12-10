<div align="center">

# dharma_perception

**What the robot sees around it: LiDAR obstacle sectors for avoidance, a fail-safe 360° safety
scan for the protective field, and the camera throttled for the fiducial detector.**

[![CI](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Nodes](#nodes) · [Pipeline](#pipeline) · [Leveling](#leveling) · [Depth camera](#depth-camera) · [Visibility](#visibility) · [Static and moving](#static-and-moving-obstacles) · [Limits](#limits) · [Parameters](#parameters) · [Launch](#launch) · [Build](#build)
[Nodes](#nodes) · [Pipeline](#pipeline) · [Leveling](#leveling) · [Depth camera](#depth-camera) · [Visibility](#visibility) · [Blind band and side cameras](#blind-band-and-side-cameras) · [Limits](#limits) · [Parameters](#parameters) · [Launch](#launch) · [Build](#build)

</div>

---

## Nodes

| Node                                        | Subscribes                                                                                                                                                 | Publishes                                                                                                                                                                                                                                |
| ------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `lidar_sector_node`                         | `input.livox_topic` (Livox CustomMsg, raw bytes) or `input.pointcloud_topic` (PointCloud2, or LaserScan with `laserscan`); TF sensor -> base, odom -> base | `perception/sector_scan` (front, avoidance), `perception/safety_scan` (360°, protective field), `perception/obstacles` (markers), `perception/cloud_preview` (the input thinned), `perception/safety_unseen` ([Visibility](#visibility)), `perception/safety_moving` ([Static and moving](#static-and-moving-obstacles)) |
| `lidar_sector_node`                         | `input.livox_topic` (Livox CustomMsg, raw bytes) or `input.pointcloud_topic` (PointCloud2, or LaserScan with `laserscan`); TF sensor -> base, odom -> base; `side_camera.topic` with `side_camera.enabled` ([Blind band and side cameras](#blind-band-and-side-cameras)) | `perception/sector_scan` (front, avoidance), `perception/safety_scan` (360°, protective field), `perception/obstacles` (markers), `perception/cloud_preview` (the input thinned), `perception/safety_unseen` ([Visibility](#visibility)), `diagnostics` (the side camera, with `side_camera.enabled`) |
| `apriltag_throttle` (`image_throttle_node`) | `in/image`, `in/camera_info`                                                                                                                               | `out/image` at `rate_hz`, every `out/camera_info`                                                                                                                                                                                        |
| `apriltag` (`apriltag_ros`)                 | the throttled camera (`fiducials_detector:=apriltag`)                                                                                                      | tag TF frames for dharma_localization                                                                                                                                                                                                    |
| `aruco_detector_node`                       | the throttled camera (default `fiducials_detector:=aruco`), `site/tags`                                                                                    | the markers declared on `site/tags` as TF frames under the camera frame, same tag convention as apriltag_ros (docking, localization)                                                                                                     |

`lidar_sector_node` takes exactly one LiDAR input topic, of type `pointcloud2`, `livox_custom`
or `laserscan` (`input.type`). Merging several LiDARs into one cloud in one frame, and
publishing the robot model (URDF and the sensor mount TF), is the robot's or the vendor's job:
the stack only receives the LiDAR data. The package defaults name no sensor: `input.type`, its
topic (`input.livox_topic` for `livox_custom`, `input.pointcloud_topic` for the others) and
`input.frame` are empty, and dharma_bringup sets them from the robot file. Without `input.type`
or its topic the node refuses to start and names the missing value (`input.type is not set`);
a cloud whose header has no frame while `input.frame` is empty blocks every sector.

`perception/cloud_preview` (PointCloud2, best effort) is every message the node could read,
thinned to `preview.max_points` points spread evenly over the scan, as float32 x, y, z in the
sensor frame with the message's frame and stamp (the stamp passes through float seconds: it is
the message's to within a microsecond, and the same as the scans'): no filter, no TF, so it also
comes while the scans are BLOCKED (a missing mount TF) and from Livox or LaserScan input. It is
built only while something subscribes. dharma_bridge draws the app's lidar view from it and
dharma_health reads the LiDAR's rate and header stamps there (`sensors.relays`), so this node is
the only one that always takes the whole cloud (2.5 MB at 10 Hz on the S10): grid_mapper_node
still takes it while mapping, localization_node with `scan_match.enabled`. A message the node
cannot read gives no preview. Its rate and stamps are those of the clouds the node read: a node
that falls behind reads only the newest cloud (below) and shows as a slow LiDAR.

With `depth.enabled`, `lidar_sector_node` also subscribes a depth camera's PointCloud2
(`depth.topic`, see [Depth camera](#depth-camera)). The LiDAR and the depth cloud are read
best effort with a queue of one (`SENSOR_LATEST` of dharma_utils): when a cloud takes longer than
the scan period, the next one processed is the newest, never an older one waiting in a queue.
Both scans are `dharma_interfaces/SectorScan` in `robot.frames.base`, stamped with the cloud time.
`ranges[i] >= range_max` is free; `ranges[i] <= SectorScan.BLOCKED` (0) means blocked or
unknown and consumers treat it as an obstacle at the robot. **Every sector is BLOCKED** when:

- a 3D LiDAR is blind: fewer than `blind.min_points` points off the robot body, or (with
  `blind.min_region_points`) a quarter of the view is empty;
- a 2D scan (`laserscan`) has no rays (an empty `ranges[]`, whatever `blind.min_points`
  says), its plane lies outside `filter.height_min..height_max` above the floor, or fewer than
  `blind.min_points` of its rays give evidence in the band. A ray gives evidence when its point
  lies in the band or, with no point (`+inf`), when its line stays in the
  band out to `safety.range_max`; the rays on the robot body give no evidence. A scan that sees
  nothing within range (open space) is therefore free, not blind. The rays without evidence (a
  pitched body tips them onto the floor or above the band) count like NaN rays (see Parse);
- the sensor mount TF (`robot.frames.base <- sensor`) or, with `filter.level_source` `tf` or
  `imu`, the roll/pitch of the base is missing: neither `robot.frames.odom -> robot.frames.base`
  nor the robot's IMU within `filter.tilt_max_age` of the cloud (see [Leveling](#leveling));
- processing raised an exception, or no usable cloud arrived for `input.timeout_sec`
  (driver down, `livox_ros_driver2` missing, only malformed messages);
- with `depth.required`, no usable depth cloud (see [Depth camera](#depth-camera)).

A malformed message (truncated CDR, wrong encapsulation, bad PointCloud2 layout) is dropped
with a throttled error (a well-formed message that says its sensor measures nothing, such as a
LaserScan without a valid `range_max` or valid angles, blocks at once instead); the node keeps running, and launch sets `respawn: true` anyway (Humble
and Jazzy; Foxy's launch cannot respawn, a crashed node stays down).

## Pipeline

1. **Parse.** The input adapter named by `input.type` turns each message into points in the
   sensor frame (`dharma_perception/inputs/`, registry `INPUTS`). `livox_custom` (old name
   `livox`): the serialized CustomMsg is read with numpy (~1 ms per Mid-360 scan, no per-point
   Python objects, `livox_ros_driver2` only needed to subscribe). Every length is validated.
   `pointcloud2`: `dharma_utils.ros.pointcloud.read_xyz`, without all-zero points (the missing
   returns of an organised cloud). `laserscan`: a 2D `sensor_msgs/LaserScan` on
   `input.pointcloud_topic`, each range up to its `range_max` a point in the scan plane (z = 0
   in the scan frame). `-inf` (REP 117: too close to measure) and other ranges below
   `range_min` are a point at `range_min`, so an object against the scanner is not free (the
   self filter still drops that point when it lies on the footprint). NaN (REP 117: invalid), a
   range of exactly 0 (no return, for several 2D drivers) and a finite range above `range_max`
   (discarded by the LaserScan definition; several drivers put error codes such as 65.5 there)
   give no point and are no evidence of free space; `+inf` gives no point and is free. Free
   space is seen out to the scan's own `range_max` only: a sector without an obstacle reads at
   most that range (a 4 m scanner gives free front sectors of 4 m, not `front.range_max`),
   measured from the sensor's mount: a 4 m scanner 0.4 m ahead of `base_link` reads at most
   3.6 m behind the robot, and a tilted scan plane only as far as it reaches level. The
   header of every scan is checked in one place before any range is read. A scan with an
   invalid header blocks every sector at once, with a throttled error
   `input blind, scans BLOCKED` naming the field; it never reads free. A header is invalid
   when `range_min` or `range_max` is not finite or `0 <= range_min < range_max` does not
   hold; when `angle_min`, `angle_max` or `angle_increment` is not finite, or
   `angle_increment` is 0; when `angle_max` lies more than one `angle_increment` (plus
   1e-4 rad of rounding) away from `angle_min + angle_increment * (len(ranges) - 1)`; or
   when the rays span more than a full turn (`|angle_increment| * (len(ranges) - 1)` above
   2π; a full turn may repeat its first azimuth). `intensities`, `scan_time` and
   `time_increment` are not read. A scan with no rays is blind and blocks. A driver whose scan
   wraps past one full turn must be cropped to one turn (in the driver or a filter node before
   this one): the header check refuses it and every sector stays BLOCKED. A ray is evidence only
   for the sector its own direction falls in, seen from the sensor's mount; a ray is never
   widened. A sector that no ray with evidence falls in is unmeasured and BLOCKED: with rays
   farther apart than a sector, the sectors between them are BLOCKED, and so is a sector whose
   rays are all NaN or 0 (a cover on the window) or hit the robot body (a mast or a handle in
   the scan plane hides what lies behind it); one invalid ray among valid ones blocks nothing.
   The rays' field runs from the first to the last ray (all around when they close a full turn),
   seen from the sensor's mount (position and rotation): a sector is seen only when all of it,
   from the robot body (`robot.footprint` grown by `filter.self_margin`, or the scan's
   `range_min`) out to its `range_max`, lies within the field. A sector partly outside it is
   BLOCKED: behind a 270° scanner, and beside the robot behind a scanner mounted at the front
   edge.
   **A scanner that does not see all around:** the stack's decided behaviour is that AUTO stops
   only when BLOCKED or blind sectors lie in the direction of motion (the sectors the planned
   motion sweeps, turning included): a blind rear blocks reversing only, so a robot with a
   front-only 2D scanner drives forward in AUTO, and a fully blind or stale scan still stops
   AUTO. dharma_navigation and the control mux of dharma_control implement this.

   A package adds an adapter without a fork: an `InputAdapter` subclass as an entry point in
   the group `dharma_perception.inputs`.
   An unknown `input.type` stops the node at start with the installed names; an adapter whose
   message package is missing logs an error and the scans stay BLOCKED.

2. **Livox noise** (in the `livox_custom` adapter). The tag byte marks points per field (bits
   0-1 adhesion between objects, 2-3 rain / fog / dust, 4-5 other; 0 high, 1 medium, 2 low
   confidence). Points at `filter.noise_level` (default: low) in the enabled fields are dropped.
3. **Self filter.** Points inside `robot.footprint` grown by `filter.self_margin` ahead,
   `filter.self_margin_side` beside and `filter.self_margin_rear` behind (negative: the value
   of `self_margin`), and points inside a part of `robot.body.boxes` grown by
   `filter.body_margin` (a LiDAR guard, a bumper: masked without a wide band that would also hide
   real obstacles next to the body). Box heights are above the standing floor; the margin
   covers a real floor a few cm lower than the nominal one.
4. **Level.** Points in base_link are rotated by roll and pitch of the base (odom -> base at the
   cloud stamp, else the robot's IMU: [Leveling](#leveling)), so the band is relative to the
   floor even while the gait pitches the body.
5. **Height band.** `filter.height_min..height_max` above the floor, with base_link
   `robot.base_height` above it. Optional `filter.ground_segmentation` estimates the floor per
   cell (lowest point within `ground_max_step`) for ramps and thresholds. Optional
   `filter.floor_fit` fits a floor plane to the points near the nominal floor within
   `filter.floor_fit_radius` (1.5 m) and measures heights there from it, with the band's bottom
   at `filter.near_height_min`: indoors the fitted floor scatters by about 1 cm, so a band from
   5 cm shows feet near the robot. A fit with fewer than 100 floor points, on a line, tilted
   more than 5° or further than `filter.floor_max_offset` from the nominal floor is not used;
   the node then warns (throttled) with the reason, and the band bottom is `filter.height_min`
   on the nominal floor. The fit is made once per cloud and also measures the band returns of
   [Visibility](#visibility).
   Steps 3 to 5 run per cloud (`core/stage.py`); a blind cloud or missing leveling blocks.
6. **Sectors.** Each sector's range is the `k`-th nearest point (`front.k`, `safety.k`, default
   2): a single dust return does not stop the robot; a sector with fewer than k points is free.
   A 2D scan gives one point per ray, so a thin obstacle (a table leg, a pole) may be hit by one
   ray only: with `input.type: laserscan` both `k` must be 1, and the node refuses to start
   otherwise.
7. **Obstacle memory.** Confirmed safety points are kept in the odom frame for
   `memory.memory_sec` and merged into the safety scan while they are hidden below the lowest
   beam (`memory.lower_fov_deg`). An odometry jump clears the memory, and so does a cloud
   stamped older than the previous one (a replay or restart). With `visibility.enabled` the
   visibility-aware grid ([Visibility](#visibility)) replaces this memory.
8. **Depth camera** (optional, below). Its obstacle points join both scans; a memory of its
   own keeps them beside the robot.

## Leveling

With `filter.level_source: tf` (the default) the roll and pitch of each cloud come from:

1. **odom -> base**, looked up at the cloud stamp. When the odometry has not caught up with the
   cloud yet (FAST-LIO publishes a scan's pose after it), the newest transform is used if its
   stamp lies within `filter.tilt_max_age` (0.2 s) of the cloud's. The gap is measured against
   the cloud stamp, not the node's clock: how late the node reads a cloud does not tilt its
   points. On the S10 Pro a cloud is read 0.13 to 0.2 s after its stamp (first point, 0.1 s
   scan, 2.4 MB through DDS); measured against the clock, FAST-LIO a little late (its newest
   pose 0.1 s before the cloud) blocked every sector. With an obstacle memory on
   (`memory.enabled`, `depth.memory_sec`) that transform must also be at most
   `filter.tilt_max_age` old by the node's clock, as before: the memory places the cloud's
   points with its pose, and a pose 0.2 s before the cloud puts them 0.3 m off at 1.5 m/s.
2. **The robot's IMU**, when no transform is that near: odometry late, restarting or missing.
   The IMU is `robot.odometry.imu`, else the first of `robot.sensors.imus`, read from its
   `robot.sensors.imu.<name>.topic`. The sample stamped nearest the cloud levels it, so its
   stamp must lie within `filter.tilt_max_age` of the cloud's: the IMU and the LiDAR on one
   clock, as FAST-LIO needs them anyway. It is turned into `robot.frames.base` by the URDF's
   `base <- IMU` (the robot file's `frame`, else the header's) and its yaw is left out. odom is
   levelled with the same IMU at the odometry start, but from the accelerometer's gravity while
   standing still (dharma_localization's bridge), not from the orientation: both agree up to the
   odometry's roll/pitch drift since and the orientation's own error. An attitude that leans on
   the accelerometer is off by atan(a/g) while the robot speeds up or brakes (5.8 degrees at
   1 m/s²). Such a cloud has no odom pose: `memory.enabled` or a depth camera with
   `depth.memory_sec` keep the IMU out (a memory left empty would show the near field free), so
   those robots stay BLOCKED without odometry. The orientation must be the IMU's attitude in a
   z-up, gravity-aligned frame (REP 145), else the cloud is BLOCKED as before:
   - a quaternion of unit norm, `orientation_covariance[0]` not -1 (no orientation);
   - not the message default (0, 0, 0, 1): a driver without orientation sends it
     (livox_ros_driver2's `/livox/imu`), and it would level any body as flat;
   - tilted less than 30 degrees;
   - within 10 degrees of the accelerometer's gravity, low-passed over 1 s (the gait, braking
     and turns average out; unchecked during the first second and without
     `linear_acceleration`).
3. **Neither**: every sector BLOCKED, `no roll/pitch of the base (odom -> base TF)`.

With `filter.level_source: imu` the order is the other way round: the IMU sample at the cloud
stamp gives every cloud its roll and pitch (the same IMU, checks and mount as above), and
odom -> base its pose (x, y, yaw) when TF has one near the cloud. Without a usable IMU sample
within `filter.tilt_max_age` odom -> base levels it (a change of source logged), without both
the cloud is BLOCKED. For a robot whose odometry's attitude drifts while the IMU's does not: the
S10 Pro's FAST-LIO came up 4.2 degrees off after a reboot under load (2026-12-10), the IMU
within 0.02 degrees of its accelerometer's gravity, and the floor 0.54 m ahead rose into the
near band. `filter.imu_fallback` is not read. A memory that needs the odom pose
(`memory.enabled`, `depth.memory_sec`) does not keep the IMU out here, as the pose comes from
TF: a cloud without odom -> base is BLOCKED instead.

The IMU is read on a node and thread of their own (`<node>_imu`, rclpy's EventsExecutor where it
exists; `DHARMA_EVENTS_EXECUTOR=0`: the plain one), so its 200 Hz never wake the executor of the
clouds and of TF (on an x86 PC 1.5 % of a core at 200 Hz). A change of source is logged with the
TF error, the IMU's reason and the roll and pitch in degrees, at most every 5 s: a change inside
those 5 s waits for their end, so the last line always names the current source. The start log
names the sources (`level='TF, IMU /s10/imu'`, or `TF only` with the reason).
`filter.imu_fallback: false` levels with TF only, as before.

## Depth camera

A LiDAR mounted high and level sees low objects only far away (see [Limits](#limits)). A depth
camera pitched down sees the floor right ahead: `depth.enabled` merges its PointCloud2
(`depth.topic`, in any frame with TF to the base) into both scans. Every cloud is filtered as
it arrives:

1. **Range.** Points farther than `depth.range_max` from the camera are dropped: stereo depth
   error grows with the square of the range (a D435 at 424 × 240: ~1 cm at 1 m, ~7 cm at 3 m).
2. **Self filter, leveling, height band**: as the LiDAR's (`filter.*`).
3. **Floor fit.** The floor is fitted in the cloud (least squares on the points near the
   nominal floor, refined twice) and heights are measured above it, so a few degrees of error in
   the mount's pitch or roll, or the body pitching, never lift the far floor into the band:
   without it, 3° more pitch than the TF says lifts the floor 2 m ahead by 10 cm, a ghost
   obstacle. A fit with too few points, on a line (a wall fills the view), tilted more than
   `depth.floor_max_tilt_deg` or more than `depth.floor_max_offset` off the nominal floor under
   the robot keeps the nominal floor. Every minute the node logs the fit as the camera mount's
   offset from its TF (`pitch_deg`, `roll_deg`): a steady value is a mount to correct.
4. **Cells.** An obstacle needs `depth.cell_points` points in one `depth.cell_size` cell: a
   wrong stereo depth is a single point, a real object stacks its points above the floor.
5. **Confirmation.** And such a cell within `depth.confirm_radius` in the previous cloud too
   (at most 0.5 s before): a wrong depth lasts one frame, an object stays. A new obstacle is in
   the scans one camera frame later.
6. **Memory.** The camera loses a low box beside the robot as it passes (an L1W's D435i at
   about 0.3 m ahead of the body). Its obstacles stay in the odom frame for `depth.memory_sec`
   and join the safety scan while they are outside the camera's view (the azimuths and
   distances its cloud covers) and below the LiDAR's lowest beam; where the camera sees again,
   it forgets them, and a silent camera forgets nothing until they expire. Remembered points
   are 5 cm cell centres (`memory.resolution`), apart from the LiDAR's memory (`memory.*`).

The newest cloud's points join every LiDAR scan while it is younger than `depth.timeout_sec`
(one point makes a sector's range: the filters above did the confirming). A silent camera, a
blind one (fewer than `depth.min_points` points off the robot body: covered, blinded), a missing
camera TF or a malformed cloud leaves the scans to the LiDAR alone, with a throttled warning;
with `depth.required` they are BLOCKED instead. RViz: the `depth` namespace of
`perception/obstacles` shows the camera's own safety sector hits.

For a RealSense D400: `enable_depth`, `pointcloud.enable` with `pointcloud.stream_filter: 0`
(no texture, so the whole depth field and not only the part the color camera sees), a low
`depth_module.depth_profile` with `decimation_filter`, and `clip_distance` a little beyond
`depth.range_max`. `cell_points` follows the density: 4 at 424 × 240 decimated by 2.

## Visibility

Off by default (`visibility.enabled: false`): nothing below changes the scans of a robot that
does not enable it. A sector without points reads free (`range_max`) in `safety_scan`, also
where no sensor looks: beside a robot whose two hemisphere LiDARs face ahead and behind, under
the lowest beam of a Mid-360, behind a LiDAR guard. The visibility model says where space is
**known free** and publishes the rest on its own topic, so a consumer can slow down towards it
without the BLOCKED semantics (BLOCKED is an obstacle at the robot, a health ERROR and speed 0
in every mode).

**Heads.** `visibility.heads` names the TF frame of every sensor head behind the one input
topic (a merged cloud of two LiDARs: two frames). They share a field of view in their own
frame: elevation `elevation_min_deg..elevation_max_deg` above the head's xy plane, azimuth
`azimuth_min_deg..azimuth_max_deg` from its x axis, from `range_min` out. The beam origin is
`optical_offset` in the head frame (a RoboSense Airy's optical centre is 4.4 cm up its z axis,
inside the dome). Optionally `visibility.masks` gives a measured transmission mask per head
(below): a beam direction that never returns off the robot is blocked by a body part inside
the driver's minimum range (a guard, an actuator), which yields no point to filter but hides
what lies behind it. The parts of `robot.body.boxes` occlude too: a cell behind a part, seen
from a head's beam origin, is not seen by that head (a part holding the beam origin is the
head's housing and is ignored).

**Static table.** Once the TF of every head is known, a table on a base_link grid
(`visibility.resolution`, out to `safety.range_max`) records which heads see every height of
`visibility.heights` (0.15 and 0.4 m above the floor) of each cell. Heights are taken above the
nominal floor and the base is taken as level. A head is **live** when at least
`visibility.min_head_points` of the cloud's points off the robot lie in the part of its field
of view no other head shares (counted on up to 4096 points spread evenly): a dead or covered
head sees nothing, so its side reads unseen instead of free (`blind.min_region_points` still
blocks the whole scan when a quarter of the view is empty). Liveness is told from the merged
cloud, which carries no head id: points in a shared part of two fields prove neither head
alive. When more than 5 % of a head's field is shared the node warns at table build; a head
with less than 5 % of its field its own (two 360° heads) is counted on its whole field, so it
reads live while the other head is. A merger that republishes a stale copy of one head's cloud
also keeps it live. Such robots need per-head topics, which this model does not read yet.

**Grid memory.** An odom grid of `visibility.grid_size` (3 m) around the robot records when
each cell was last observed (every height seen by a live head: known free). Each obstacle cell
keeps the band of heights its points had (from the floor when its lowest point is near the
band bottom) and its point nearest the robot, which is what joins `safety_scan` and
`sector_scan` (k = 1) while no head sees the cell. It is cleared when a live head sees the cell
at a height inside that band: a person who walks away from a cell seen only at 0.4 m is gone
at once, a 15 cm box seen over at 0.4 m is kept. With `visibility.hold_sec` an obstacle stays
that long after it was last seen even where a head sees its cell free (a dark object, a missed
ring, a skipped cloud), and with `visibility.clear_sec` its cell must be seen free that long
without a break (seen occupied or unseen again starts over); both 0 (the default): cleared on
the first free observation. A person who walks away clears within about the longer of the two,
not `memory_sec`. A cell on the robot or in its self-filter band (the cells `safety_unseen`
skips) is no observation, as the filter drops what is there, and takes no obstacle: an obstacle
the robot comes up to stays until its cell is seen off the band, and band returns (a guard
leak, a leg) never become one. It decays after `visibility.memory_sec` of
time while the robot moves (standing still beside a wall keeps it; 0: no time limit) or
`visibility.memory_distance` of travel (0: no travel limit). A BLOCKED cloud (blind, a TF
hiccup) keeps the grid; it is cleared on a loss of continuity only: no odom pose (a cloud
leveled by the IMU, where known free is then what the heads see now), an odom jump, an older
stamp, or no usable cloud for longer than `memory_sec`. The grid does not need the pose, so the
IMU still levels (`memory.enabled` keeps the IMU out only when visibility is off).

**`perception/safety_unseen`** (`dharma_interfaces/SectorScan`, published only with
`visibility.enabled`, in the same callback as `safety_scan` with the same header, layout and
QoS). `ranges[i]` is the distance from base_link along sector i at which space stops being
known free: the nearest sample (3 bearings per sector, every `visibility.resolution` m) off
the robot that no live head sees now and that was not observed within
`visibility.seen_free_sec` (1 s). A sample is on the robot inside `robot.footprint` grown by the
self-filter bands or inside a part of `robot.body` grown by `filter.body_margin` (the same
outline the self filter uses, not the enclosing reach box): the free space beside a guard bar
reads unseen from there when the guard shadows it. `ranges[i] >= range_max`: no unseen space
within `range_max`. With `visibility.band_contact`, `safety.k` returns inside the self-filter
band (off the footprint and off every part, within the height band) set their sector to their
range: possibly in contact, never free. The topic carries BLOCKED (0) only when the input is
invalid (the scans are BLOCKED, or a head's TF is still missing): consumers read that as all
unseen, not as an obstacle. Remembered obstacles are in `safety_scan`; unseen space is only
here. Moving at 0.7 m/s past the slab beside an S10, the slab was seen ahead less than a
second earlier and stays known free; standing still, it turns unseen after `seen_free_sec`.

**Needs the known-free rule.** With visibility on, the grid replaces the near-field memory and
the IMU levels clouds without a pose, so only the known-free rule of the motion side
(`known_free.enabled` on `control_mux_node` and `path_follower_node`, dharma_control) keeps the
robot out of the space no head sees. The robot check (`check_robot`, the launch) reports a
stack file that enables one without the other.

**Occlusion** is by the field of view, the mask and `robot.body` only: an obstacle does not
shadow what lies behind it. The shadow is cast from the head's beam origin, not from
base_link, so a near obstacle at an oblique bearing hides space in other sectors than its own
(at (0.6, 0.3) m an S10's front head loses the bearings around 37°, the obstacle sits at 27°):
a second object there reads known free while the first one hides it.

**Measuring a mask** (`ros2 run dharma_perception visibility_mask`). Stand the robot still
indoors, walls within about 10 m all around, nobody within 3 m, and record 10-30 s of the
input topic (`ros2 bag record <topic>`). Then

```bash
ros2 run dharma_perception visibility_mask --bag BAG --topic /LIDAR/POINTS \
  --head front_lidar_link 0.22417 0 0.0007 0 -1.5707 -3.14159 \
  --head back_lidar_link -0.22417 0 0.0007 0 -1.5707 0 \
  --elevation 0 90 --range-min 0.2 --offset 0 0 0.044 \
  --footprint 0.42 0.42 0.23 --base-height 0.29 \
  --boxes 0.44 0.53 -0.07 0.07 0.30 0.40 --out masks/
```

with the heads' `base_link` poses (x y z roll pitch yaw, as in the URDF), the visibility values
and the robot's footprint and body parts. Each head's points (the nearest head that has them in
view) are binned by elevation and azimuth in its frame (`--steps`, 2° by 2°: at least twice the
ring spacing, an Airy's rings are about 0.94° apart); a bin is open when it returns off the
robot (outside the footprint grown by `--margin` and the boxes) in at least `--min-fraction`
(0.2) of the clouds. An upward bin (above `--sky-deg`) without any return met nothing to return
from and stays open. A body part blocks a connected patch of directions: closed bins in a patch
of fewer than `--min-region` (6, 8-connected, azimuth wrapping) are sampling noise (dark or
grazing floor returns) and are opened. A dead or missing channel leaves a closed ring (a line a
bin or two tall across the azimuths), and near the head's axis a bin spans almost no angle:
closed runs between open bins no longer than `--close-gaps-deg` (2°, ISO 3691-4 test piece B's
70 mm at 2 m; 0: off) along the elevation, and along the azimuth where a bin spans a quarter of
that or less, lie between beams that see any real obstacle, and are opened. One `<head>.npz` per head (`open`, the bin edges in
degrees, the head and the number of clouds) and one line of numbers per head are written: the
share of open bins, of downward bins closed, the lone bins opened (`speckle_opened`) and the gap
bins opened (`gaps_opened`). A
cloud bag in another frame than `base_link` takes `--cloud-pose`; `--npz` reads clouds saved as
arrays `x_<i>`, `y_<i>`, `z_<i>`. Name the files in `visibility.masks` (absolute, from `~`, with
environment variables, or `<package>/<path>` in a package's share), one per head in the order
of `visibility.heads`, or none (the field of view alone). On the S10 Pro the guard bar and the hip actuators block a
large share of the downward bins of each Airy (the geometry analysis measured 41 % ahead and
35 % behind of the beams that would meet the floor within 2.5 m), so with the mask the space
right ahead and between the legs reads unseen while standing. Record the mask again after any
change to the body, the guards or the LiDAR mounts.

## Static and moving obstacles

Off by default (`moving.enabled: false`): nothing is published and nothing else changes. Every
obstacle of `safety_scan` may be a person walking up to the robot, so the protective field
keeps a person allowance (`field.human_speed`, `safety.human_speed`) around all of them, and
the robot cannot pass a pillar or a parked trolley closely in a narrow aisle. With
`moving.enabled` the node tells the obstacles that stay in place (**static**) from the rest
(**moving**, or not known to be static) and publishes the safety scan without the static ones,
so the motion side can keep the allowance for what moves and pass what stands closely (with a
speed cap of its own near static obstacles). It needs the visibility grid
(`visibility.enabled`, [Visibility](#visibility)); the node refuses to start without it.

**`perception/safety_moving`** (`dharma_interfaces/SectorScan`, QoS as `safety_scan`). One with
every `safety_scan`, BLOCKED ones included, published in the same callback right after it, with
the same header (stamp and frame), `angle_min`, `angle_increment`, `range_max` and number of
ranges. `ranges[i]` is what `safety_scan` would read in sector i without the static obstacles:
the `safety.k`-th nearest LiDAR point that is not static, the remembered grid obstacles that
are not static, and the depth camera's obstacles (never static); `range_max`: nothing that is
not static, as `safety_scan` encodes nothing. A sector `safety_scan` reads BLOCKED (or NaN) is
copied unchanged: blocked or unknown is never static. So per sector `safety_moving >=
safety_scan`, equal where the k nearest points are not known static (the k rule applies to the
points not static: one moving point alone behind a static one is dropped as `safety_scan`
drops a lone point). **Consumers** match it to `safety_scan` by stamp, and read a missing or
stale `safety_moving` (none with the safety scan's stamp, or older than their timeout) as
everything moving, i.e. `safety_scan` itself: today's behaviour.

**Static.** On the odom grid of the visibility model (`visibility.resolution`, 5 cm cells), a
cell is in place while the grid keeps an obstacle within `moving.tolerance` (0.10 m) of it
without a break: seen now, held (`visibility.hold_sec`) or remembered out of view. Its time in
place counts while a head observes it or a point lies within tolerance, never while it is out
of view: an obstacle remembered beside the body keeps what it was (static stays static,
moving stays moving, nothing settles unseen). It is static after `moving.static_after_sec`
(1.5 s) in place, or after `moving.settle_sec` (3 s) when it **appeared**: when free space was
seen in the cell within `moving.appear_window_sec` (2 s) before. Seen free: a head observes the
cell at some height of `visibility.heights` with no point within tolerance, all of that inside
the heads' view, for `visibility.clear_sec` without a break (the grid's own rule; one missed
return of a dark object is not free space). A first point in a cell seen free within
`appear_window_sec` means the obstacle moves: everything within tolerance of it starts over as
appeared, so a person who walks in and stops turns static `settle_sec` after stopping, a box
pushed onto free space is moving at once, and a person pacing over the same spot stays moving
even while the grid holds the spot (`hold_sec`). The owner accepts that a person standing
still for `settle_sec` counts as static. Everything else is moving: points beyond the grid
(`visibility.grid_size`, 3 m: about 1.5 to 2.1 m from the robot), every point when the cloud
has no odom pose (leveled by the IMU) or the head mounts are unknown, the depth camera and its
memory, and everything after the grid is cleared (an odom jump, an older stamp, a gap longer
than `visibility.memory_sec`), until it has stayed in place again.

**Tolerance.** Odometry jitters by a few cm (FAST-LIO) and an edge slides between 5 cm cells:
within `tolerance` it is the same obstacle, so a static box stays static under ±3 cm of
jitter. The price: a point within `tolerance` of a static obstacle is static too (a person
touching a static box is moving only from 10 cm off it), and a moving point within about twice
`tolerance` of a static obstacle sets that edge of it moving again for `settle_sec`. The
control side's speed cap near static obstacles covers the first.

**Edge of the view.** A cell whose centre a head sees can hold points just outside its field of
view; the grid drops such an obstacle (with `hold_sec` 0 at once). An obstacle the robot drives
past beside an S10's unseen slab then comes back out of the slab moving for `static_after_sec`
(never as appeared: a cell within tolerance of unseen space is never seen free). With the
S10's `visibility.hold_sec` 1.5 and `clear_sec` 0.4 it stays static through the slab and out.

**Cost.** Per cloud the grid update (a few dilations of the grid) and one cell lookup per
LiDAR point within the grid's reach; the sectors are binned again only where a static point
was. On an S10-sized cloud (98k points, 30k in range) 0.8 ms of the cloud's 9 ms on an Intel
Core Ultra 9 285K (`test_moving_pipeline.py` prints it); expect about three times that on the
RK3588 (one A76 core).
## Blind band and side cameras

Some robots never see the floor right beside their body. The two hemisphere LiDARs of an S10
Pro face ahead and behind from x = ±0.224 m: the strip |x| < 0.22 m lies outside both fields at
every distance, and the masks close the low diagonals. Standing, `safety_unseen` starts right
at the self-filter band all round (0.30 m at ±90°, 0.35-0.40 m at the diagonals, 0.55-0.60 m
ahead and behind), and the known-free rule (dharma_control) refuses every turn in place, in
REMOTE and AUTO, anywhere: the swept corners enter that band at once.

**`visibility.body_band`** (m; 0, the default: off) skips that band. Unseen space within this
distance of the body, beside it (between its rear and front edges), reads known free; ahead of
the nose and behind the tail it never does: someone standing right at the nose is inside the
head's minimum range and hides everything behind them, and an S10 with the band all round
walked into a person there (2026-12-11). The body is the outline `safety_unseen` already leaves
out (`robot.footprint` grown by the self-filter bands, the `robot.body` parts grown by
`filter.body_margin`), the distance is Euclidean (rounded corners). Unseen space beyond it is
reported as before, from the band's edge where it reaches it (exactly, not at the next sample):
the strip beside an S10 from 0.28 m + `body_band` on, the space behind a wall or around a
corner where it was. A ray's unseen space never starts nearer than without the band. Band
returns (`band_contact`) still read possibly in contact, and obstacles seen or remembered there
stay in `safety_scan`. The band is static: it is worked out once, with the rays.

Measured on the S10 (the bag of 2026-12-10 replayed through the visibility code, both heads
live, the robot's masks), the share of each ring around the banded body no head sees:

| Distance from the body (m) | Ahead (≤ 30°) | Behind (≥ 150°) | Beside (60-120°) | Diagonals |
| -------------------------- | ------------- | --------------- | ---------------- | --------- |
| 0.00-0.04                  | 100 %         | 100 %           | 100 %            | 100 %     |
| 0.06-0.08                  | 52 %          | 54 %            | 100 %            | 100 %     |
| 0.10-0.12                  | 21 %          | 42 %            | 100 %            | 95 %      |
| 0.12-0.14                  | 1 %           | 10 %            | 100 %            | 95 %      |

Ahead and behind the heads see the floor again 0.04-0.14 m off the body (0.04 at 0° and 180°,
up to 0.14 at ±20-30° and ±150-160°); beside the body and at the diagonals never, at any
distance. (Measured with the band all round, before it was limited to beside the body.)
`body_band: 0.12` is the smallest value that removes the band ahead and behind (left:
the edges of the diagonal wedges at +31-35° and ±146-150°, a mask gap at +164-168°), and with
the S10's turn limits of today (creep 0.10/0.12 m/s at 0.3 rad/s or faster, 7-8 cm on after the
turn, `turn_drift` 0.12 m) the replayed turns in place pass the known-free rule from 0.09 m on
(0.08: all refused); faster turns are capped at `known_free.turn_drift_rate`, never refused. A
body that turns faster sweeps further before it stops: with a creep circle of 0.20 m at 0.6
rad/s the turns pass from 0.16 m, with 0.08 m at 1.0 rad/s (a 47° stop) from 0.25 m.
Beyond the band the strip beside the S10 stays unseen.

**Side cameras** (`side_camera.*`; off, the default: shadow mode, nothing is read). The rule
for the band: skip it unless a camera sees something there, then keep off that side. With
`side_camera.enabled`, lidar_sector_node subscribes `side_camera.topic` (`PointCloud2`, x y z in
the base frame or a frame fixed to it with TF; the S10's node also sends `near`, unused here)
and keeps of the newest cloud the points within `side_camera.max_distance` of the body (the same
outline as above). Points on the robot itself (`robot.footprint`, the `robot.body` parts) are the
robot and dropped, as by the self filter; points in the self-filter band count (possibly
touching). While the cloud is younger than `side_camera.max_age` (since it arrived) every
`safety_scan` takes them as obstacles: per sector the nearer of the LiDAR's range and the
points', with the scan's sectors and ranges (from base_link). A BLOCKED sector stays BLOCKED
and a LiDAR obstacle is never cleared. Older or missing data adds nothing, and the node reports
a WARN on `diagnostics` (`lidar_sector: side camera`, stale) and in its log; a malformed cloud
or a frame without TF is dropped the same way. `sector_scan` (avoidance), the grid memory and
`safety_unseen` do not take them. The merge is the pure function
`core.side_camera.merge_points(ranges, angle_min, angle_increment, xy)`, for any scan in the
safety layout (a scan of moving obstacles too: camera points count as moving).

Keep `side_camera.max_distance` at least `visibility.body_band`, and wider where the corners of
a fast turn sweep further out. S10: `visibility.body_band: 0.12` with `side_camera.enabled`,
`max_age: 0.6` (the node sends 2-3 clouds per second: one may be late) and `max_distance: 0.3`.

**What stays blind.** Inside the band, whatever the side cameras do not see (outside their
fields of view, too low or too thin for their detector, while they are stale) reads free: the
band is skipped by decision, not observed. Beyond `side_camera.max_distance` the
cameras' points are not used, and beyond `body_band` the strip and the diagonals stay unseen
(the known-free rule keeps the robot out of them as before).

## Limits

- **Near-field blind zone.** A Mid-360 sees down to -7°: mounted 0.53 m above the floor it sees
  a 10 cm object only beyond ~3.5 m. The memory keeps objects seen earlier, but an object that
  appears inside the zone (placed there, or the robot turned on next to it) is not seen. Use a
  pitched mount, a [depth camera](#depth-camera) or a near-field sensor (bumper, ToF, 2D
  scanner) where this matters. A depth camera has a blind zone of its own: right in front of
  the robot below its lowest ray, and beside the robot outside its field of view.
- **Negative obstacles** (stairs down, holes, platform edges) are not detected: missing floor is
  not an obstacle here.
- **Motion distortion.** The scan is not deskewed: a Mid-360 frame spans 100 ms, a point is up
  to `v * 0.1` m off (8 cm at 0.8 m/s, ~2° at 0.4 rad/s). Latency budget from first point to
  published scan: frame 100 ms + driver/transport ~5-10 ms + processing ~10-15 ms (20k points, one desktop core; measure on the target); keep
  `robot.limits.reaction_time` above it (0.25 s default) and the protective field margins
  above the distortion.
- **Sector quantization.** The nearest point of a sector stands for the whole sector:
  72 safety sectors are 5° wide (17 cm at 2 m); raise `safety.num_sectors` for finer fields.
- This is a software safety channel. It does not replace a safety-rated scanner or a hardware
  e-stop (see dharma_control).

## Parameters

`lidar_sector_node` declares typed parameters with ranges and descriptions
(`ros2 param describe`); safety values are read-only at runtime and validated at start. The
robot comes from the shared `robot.*` profile (`frames`, `footprint`, `base_height`, `limits`).
Defaults: [config/perception_params.yaml](config/perception_params.yaml).

The Dharma console's menuconfig ([dharma_console](../../system/dharma_console))
lists every node as launched (`console.py`, entry point `dharma.console`), `apriltag` with the
parameters found in the files.

| Parameter                                                                 | Default                                       |                                                                                                                      |
| ------------------------------------------------------------------------- | --------------------------------------------- | -------------------------------------------------------------------------------------------------------------------- |
| `input.type`                                                              | empty (required)                              | adapter ([Pipeline](#pipeline)): `livox` / `livox_custom` on `input.livox_topic`, others on `input.pointcloud_topic` |
| `input.livox_topic` / `input.pointcloud_topic`                            | empty (the one `input.type` reads: required)  | the LiDAR topic                                                                                                      |
| `input.frame`                                                             | empty                                         | sensor frame when the header has none                                                                                |
| `input.timeout_sec`                                                       | `0.5`                                         | no usable cloud this long: BLOCKED                                                                                   |
| `front.num_sectors` / `fov_deg` / `range_max` / `k`                       | `32` / `180` / `8.0` / `2`                    | avoidance scan, centred ahead; `fov_deg: 360` with `num_sectors: 72` for 360 deg avoidance (reversing)               |
| `safety.enabled` / `num_sectors` / `range_max` / `k`                      | `true` / `72` / `4.0` / `2`                   | protective field scan; `laserscan`: `k: 1` in both scans                                                             |
| `filter.level_source`                                                     | `tf`                                          | `tf`: level with odom -> base, else the IMU; `imu`: the IMU, else odom -> base (pose from TF) (neither: BLOCKED); `none`: base assumed level |
| `filter.tilt_max_age`                                                     | `0.2`                                         | odom -> base or IMU sample at most this far from the cloud stamp (s)                                                 |
| `filter.imu_fallback`                                                     | `true`                                        | `level_source: tf`: the robot's IMU levels without odom -> base ([Leveling](#leveling)); `false`: TF only            |
| `filter.height_min` / `height_max`                                        | `0.10` / `1.60`                               | band above the floor (m)                                                                                             |
| `filter.self_margin`                                                      | `0.05`                                        | footprint margin of the self filter ahead (m); also beside and behind unless set there                               |
| `filter.self_margin_side` / `self_margin_rear`                            | `-1.0` / `-1.0`                               | band beside / behind the body (m); negative: `self_margin`                                                           |
| `filter.body_margin`                                                      | `0.02`                                        | `robot.body.boxes` parts grown by this in the self filter and the unseen samples (m)                                 |
| `filter.floor_fit` / `floor_fit_radius` / `floor_max_offset`              | `false` / `1.5` / `0.05`                      | heights above a floor plane fitted within the radius (m); a fit further off the nominal floor is not used            |
| `filter.floor_height_topic` / `floor_height_timeout` / `floor_height_min` / `floor_height_max` | `""` / `1.0` / `0.10` / `0.80` | `std_msgs/Float32`: base_link above the floor now (a robot that stands at more than one height); the floor of the band, the near field and a 2D scan's plane; older or outside the range: `robot.base_height` (warned). The `robot.body` boxes stay at `base_height` |
| `filter.near_height_min`                                                  | `0.10`                                        | band bottom within `floor_fit_radius` on a fitted floor (m)                                                          |
| `filter.ground_segmentation`                                              | `false`                                       | per-cell floor height                                                                                                |
| `filter.drop_adhesion_noise` / `drop_particle_noise` / `drop_other_noise` | `true` / `true` / `false`                     | Livox tag fields                                                                                                     |
| `memory.enabled` / `memory_sec` / `radius`                                | `true` / `10.0` / `5.0`                       | obstacle memory                                                                                                      |
| `memory.lower_fov_deg`                                                    | `-7.0`                                        | lowest beam (near-field zone)                                                                                        |
| `blind.min_points` / `regions` / `min_region_points`                      | `100` / `4` / `0`                             | blindness                                                                                                            |
| `depth.enabled` / `topic`                                                 | `false` / `/camera/camera/depth/color/points` | depth camera PointCloud2 merged into both scans                                                                      |
| `depth.timeout_sec` / `required`                                          | `0.3` / `false`                               | an older cloud is not merged: the LiDAR alone (`required`: BLOCKED)                                                  |
| `depth.range_max` / `min_points`                                          | `3.0` / `200`                                 | farther from the camera: dropped; fewer points: the camera is blind                                                  |
| `depth.cell_size` / `cell_points` / `confirm_radius`                      | `0.05` / `4` / `0.15`                         | an obstacle cell and its confirmation in the previous cloud (0: off)                                                 |
| `depth.floor_fit` / `floor_max_tilt_deg` / `floor_max_offset`             | `true` / `5.0` / `0.05`                       | heights above the fitted floor; limits of an accepted fit                                                            |
| `depth.memory_sec`                                                        | `6.0`                                         | camera obstacles out of its view stay this long (0: off)                                                             |
| `visibility.enabled`                                                      | `false`                                       | `perception/safety_unseen` and the grid memory instead of `memory.*` ([Visibility](#visibility))                     |
| `visibility.heads` / `masks`                                              | `[]` / `[]`                                   | TF frames of the sensor heads; a measured mask per head (`.npz`), or none                                            |
| `visibility.elevation_min_deg` / `elevation_max_deg`                      | `-90` / `90`                                  | beams above the head's xy plane (deg)                                                                                |
| `visibility.azimuth_min_deg` / `azimuth_max_deg`                          | `-180` / `180`                                | beams from the head's x axis (deg)                                                                                   |
| `visibility.range_min` / `optical_offset`                                 | `0.1` / `[0, 0, 0]`                           | not seen closer to the beam origin (m); the beam origin in the head frame (m)                                        |
| `visibility.heights` / `resolution`                                       | `[0.15, 0.4]` / `0.05`                        | heights above the floor a head must see in a cell; cell size (m)                                                     |
| `visibility.grid_size` / `seen_free_sec`                                  | `3.0` / `1.0`                                 | edge of the odom grid (m); observed this recently: known free (s)                                                    |
| `visibility.memory_sec` / `memory_distance`                               | `10.0` / `5.0`                                | an unseen obstacle is kept this long while moving (s; 0: no time limit) or this far of travel (m; 0: no limit)       |
| `visibility.min_head_points` / `band_contact`                             | `100` / `true`                                | fewer points in the part of its view no other head shares: dead; band returns read unseen at their range             |
| `visibility.hold_sec` / `clear_sec`                                       | `0.0` / `0.0`                                 | an obstacle stays this long after last seen; its cell must be seen free this long without a break to clear it (s); `moving.*`: free space after `clear_sec` |
| `visibility.still_forget_sec`                                            | `0.0`                                     | an unseen obstacle is forgotten this long after it was last seen, the robot moving or not (0: never; `memory_sec` counts moving time only) |
| `moving.enabled`                                                          | `false`                                       | `perception/safety_moving`: the safety scan without its static obstacles ([Static and moving](#static-and-moving-obstacles)); needs `visibility.enabled` |
| `moving.static_after_sec` / `settle_sec`                                  | `1.5` / `3.0`                                 | in place this long: static; when it appeared where free space was seen: `settle_sec` (s)                             |
| `moving.appear_window_sec` / `tolerance`                                  | `2.0` / `0.10`                                | free space seen this recently before an obstacle: it appeared (s); points this close are the same obstacle (m)      |
| `visibility.body_band`                                                    | `0.0`                                         | unseen space this close to the body reads known free (m; 0: off; S10 0.12) ([Blind band and side cameras](#blind-band-and-side-cameras)) |
| `side_camera.enabled` / `topic`                                           | `false` / `/side_camera/obstacles`            | merge the side cameras' obstacles (`PointCloud2`) near the body into `perception/safety_scan`                        |
| `side_camera.max_age` / `max_distance`                                    | `0.6` / `0.3`                                 | received longer ago: nothing added, diagnostics WARN (s); points this close to the body count (m)                    |
| `preview.max_points`                                                      | `4000`                                        | points of `perception/cloud_preview`, spread evenly (0: the header alone)                                            |
| `publish_markers`                                                         | `true`                                        | `perception/obstacles`                                                                                               |

## Fiducial markers

`aruco_detector_node` (OpenCV `cv2.aruco`, 4.2 to 4.7+ APIs) detects the markers the active site
declares. It subscribes to `site/tags` (`dharma_interfaces/SiteTags`, latched, published by
dharma_mapping's `site_manager_node` from the site's `tags.json`): every tag with an `id`, a
`family` and a `size` becomes a marker, and each new message replaces the whole table, so a site
switch needs no restart. Supported families are the AprilTag ones (`tag16h5`, `tag25h9`,
`tag36h10`, `tag36h11`) and the ArUco ones (`aruco_4x4_50` to `aruco_7x7_1000`, `aruco_original`
and `aruco_mip_36h12` where the installed OpenCV has it); one site may mix them. A tag
without id, family or size, of another family, or with an id declared twice is skipped with a
warning that names its frame. Until the first message the node detects nothing and warns once.

On the rectified, throttled camera (mono8, rgb8, bgr8, rgba8, bgra8) it refines the corners
(AprilTag edge fitting for the AprilTag families where OpenCV has it, sub-pixel corners
otherwise), estimates each pose with `solvePnP` (IPPE_SQUARE, edge length `size`) and
broadcasts `<image frame> -> <frame>` at the image stamp. For an AprilTag this is the frame apriltag_ros gives it (`pose_estimation_method:
pnp`): x to the right of the printed tag, y up, z out of it toward the viewer, so maps recorded
with apriltag_ros stay valid. An ArUco marker gets the same turn from OpenCV's marker frame (z
toward the viewer, x to the left of the printed marker, y down). Poses beyond `max_distance` are
dropped.

The package defaults hold no tag ids, frames or sizes: a site's tags live in its `tags.json`
only. `fiducials_detector:=apriltag` (apriltag_ros, which reads its table only at start)
therefore publishes no site frames until the product's parameter file sets the `apriltag`
node's `tag.ids`, `tag.frames` and `tag.sizes`, equal to the site's `tags.json`.

| Parameter      | Default |                                        |
| -------------- | ------- | -------------------------------------- |
| `max_distance` | `6.0`   | m, poses further than this are dropped |

## Launch

```bash
ros2 launch dharma_perception perception.launch.py robot_params:=robot.yaml
ros2 launch dharma_perception perception.launch.py fiducials:=true params_file:=site.yaml
ros2 topic hz /perception/safety_scan
```

| Argument                       | Default                    |                                                                  |
| ------------------------------ | -------------------------- | ---------------------------------------------------------------- |
| `params_file`                  |                            | parameters on top of the package defaults                        |
| `robot_params`                 |                            | the product's robot profile (`/**: ros__parameters: robot: ...`) |
| `use_sim_time`                 |                            | `true` in simulation (empty: not set)                            |
| `log_level`                    | `info`                     |                                                                  |
| `fiducials`                    | `false`                    | `apriltag_throttle` + the tag detector                           |
| `fiducials_detector`           | `aruco`                    | `aruco` (`aruco_detector_node`) or `apriltag` (`apriltag_ros`)   |
| `camera_image` / `camera_info` | `/camera/camera/color/...` | camera topics                                                    |
| `draw_tags`                    | `false`                    | `apriltag_draw_node` (debug, needs that package)                 |

`fiducials`, `draw_tags` and `use_sim_time` take `true` / `1` / `yes` / `on` or `false` / `0` /
`no` / `off`; any other word stops the launch with an error. A set `params_file` or
`robot_params` that does not exist stops it too.

The defaults key each node's section `/**/<node>`, so the launch file works inside a
`PushRosNamespace` group: the nodes then run as `/<namespace>/<node>` and still read them (on
Foxy, which matches only `/**` and the full name, the launch file hands each node a copy of
every file). rcl keeps one section per name across the files (defaults, then `robot_params`,
then `params_file`), a later file's values laid over the earlier ones of the same name, and
applies the sections that match the node in the order their names first appear. The defaults
name an empty `/**` first and `/**/<node>` second, so on Foxy, Humble and Jazzy the order is
fixed whatever the file order: `/**`, then `/**/<node>`, then the node's full name
(`/lidar_sector_node`, `/robot1/lidar_sector_node`; the bare `lidar_sector_node` is the full
name at the root and matches nothing in a namespace). A later section wins; for the same section
the later file wins. So:

- To override a default, write it under the node's full name. That beats every other section
  in any file, and in `params_file` it beats `robot_params`.
- A `/**/<node>` entry beats the defaults and `/**`, but loses to the node's full or bare name
  in any file, an earlier one too.
- A `/**` entry (the robot profile) never changes a value that the defaults or a node section
  set; it only adds the values they leave out (`robot.*`).

The launch warns about every key of `robot_params` or `params_file` that an earlier file beats
this way. The launch arguments win over every file.
On Foxy, one file must not name the same node both as `/**/<node>` and by its full name: the
launch stops with an error.

## Build

Needs [`dharma_utils`](../../core/dharma_utils) and
[`dharma_interfaces`](../../core/dharma_interfaces) (same workspace);
`livox_ros_driver2` at runtime for the Livox input, and `apriltag_ros` only with
`fiducials_detector:=apriltag`. Runs on ROS 2
Foxy (Python 3.8), Humble and Jazzy; on Foxy (Ubuntu 20.04) install loguru with `pip3 install
loguru`.

```bash
cd Dharma                          # the hub workspace: the stack is in src/dharma
rosdep install --from-paths src --ignore-src -y --skip-keys livox_ros_driver2
colcon build --packages-up-to dharma_perception
colcon test --packages-select dharma_perception && colcon test-result --verbose
```

Tests: `test/unit` (core, no ROS), `test/ros` (in-process node tests and the input adapters; the
Livox path is fed serialized bytes through the node's raw callback `on_input`, so it runs
without `livox_ros_driver2`), `test/test_style.py`. Lint: `pre-commit run --all-files`.

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one folder per part in the hub:
[utils](../../core/dharma_utils) ·
[interfaces](../../core/dharma_interfaces) ·
[odometry](../../estimation/dharma_odometry) ·
[localization](../../estimation/dharma_localization) ·
**perception** ·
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
and passes its robot and site values in its own parameter files, on top of the package defaults
in `config/`. Releases follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_perception is released under the [Apache License 2.0](LICENSE).
