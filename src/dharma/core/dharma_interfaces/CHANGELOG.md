# Changelog

All notable changes to dharma_interfaces. Format: [Keep a Changelog](https://keepachangelog.com), versions
follow [SemVer](https://semver.org).

## [Unreleased]

### Added

- `SiteTag`: `name` (the operator's label; the frame when the tags file names none), `surveyed`
  and the map pose `x`, `y`, `z`, `yaw`.
- `srv/SetTag` (name, new_name, family, id, size, role, set_role, replace -> success, message,
  site, tag): the site manager's `site/declare_tag`, `site/edit_tag` and `site/delete_tag`.
- `srv/RecordTag` (frame, timeout_sec -> success, message, circular, x, y, z, yaw, samples,
  std_m, std_yaw): localization's `localization/record_tag`.
- `srv/SetChargingPoint` (x, y, yaw in the map frame -> success, message): the site manager
  stores the active site's charging point.
- `SiteStatus`: `has_charging_point`, `charging_x`, `charging_y`, `charging_yaw`.
- `srv/SetDockPose` (site, x, y, yaw in the map frame -> success, message): the site manager
  stores a site's docked pose, the robot's map pose while it rests on its charging pile; a
  request for another site than the active one is refused.
- `SiteStatus`: `has_dock_pose`, `dock_x`, `dock_y`, `dock_yaw` (the active site's
  `dock_pose.json`).
- `LocalizationStatus.source`: the comment lists `dock` (the robot resting on its charging
  pile) and `carried_over` (the pose kept across a short odometry restart).
- `DockingStatus`: the states `GOING`, `ALIGNING`, `PROGRAM` of docking at a charging point, and
  `mode` (`tag`, `charging_point`) and `charge_state` (the driver's word: idle, docking,
  charging, undocking, error). At a charging point with a `charge_state`, `charging` is that
  word being `charging`; otherwise the battery's charging (or full) status, as before.

## [0.4.0] - 2026-12-08

### Changed

- README: the Dharma section lists every part of the stack, as the other packages' READMEs do.

## [0.3.0] - 2026-12-07

### Added

- `TripStatus` (`odometry/trip`): distance, moving time and speeds of the LiDAR-inertial
  odometry since the last reset, from dharma_odometry's `odometry_monitor_node`.
- `DockingStatus` (`docking/status`): the docking state machine of dharma_navigation's
  `docking_node` (centring on the dock tag, approach, engage, charge, undock).
- Foxy support: ROS 2 Foxy (Ubuntu 20.04) in the CI matrix next to Humble and Jazzy.
- `SiteTag`, `SiteTags` (`site/tags`): the fiducial tags declared in the active site's tags
  file (TF frame, marker id, family, size, and the `dock` role), published latched by
  dharma_mapping's `site_manager_node`. Primitives and `std_msgs/Header` only.
- `ControlStatus.docking_source`: names the docking source, the second command publisher, while
  docking drives the robot in `MODE_AUTO`; empty when docking does not drive. Additive: every
  existing field, name and value is unchanged.

### Changed

- `DockingStatus`: state 6 `SITTING` is renamed `ENGAGING` (the engage hooks run), and the state
  comments no longer assume a legged robot. The value 6 is unchanged; code that names
  `SITTING` must use `ENGAGING`.
- `SectorScan`: the contract now says that a blocked or NaN range is tested first and wins over
  `range_max`, and that a scan is invalid and must be treated as fully blocked when
  `angle_min`, `angle_increment` or `range_max` is not finite, when `angle_increment == 0` or
  `range_max <= 0`, or when `ranges` is empty. A negative `angle_increment` is valid (clockwise
  sectors), as `dharma_utils` and `dharma_control` already accept it. Before, a `range_max` of
  0.0 made a 0.0 range both clear and blocked, and a consumer that tested clear first read a
  blind sensor as free space. The fields and constants are unchanged.
- `NavigationStatus`: the comments say that `navigation/status` is latched, as
  `path_follower_node` publishes it and the README states, and `JOINING` no longer assumes a
  legged robot ("moving to the path"). Names and values are unchanged.
- `DockingStatus`: the `CHARGING` comment says that docking waits for the battery to report
  charging only when a charge confirmation is configured; by default dharma_navigation's
  docking goes on to `DOCKED` at once. `NavigationStatus.pause_reasons` lists `disarmed` next
  to the other reasons `path_follower_node` reports. Comments only: names and values are
  unchanged.

## [0.2.0] - 2026-10-23

### Added

- Typed status messages: `ControlStatus`, `HealthStatus`, `LocalizationStatus`,
  `OdometryStatus` (enum constants instead of strings and JSON).
- `SectorScan.BLOCKED`: blocked or unknown sectors are obstacles at the robot.
- `NavigationStatus` pause reasons and progress, `MappingStatus.rejected`, `SiteStatus.routes`,
  `SetMode.source` for several operator sources.

### Changed

- `AvoidanceCommand`: `steering_bias` split into `heading_offset` (rad) and `yaw_rate_bias`
  (rad/s).
- `Waypoint`: float64, yaw in radians (was degrees); `StopPointEvent` yaw in radians, event enum.
- `NavigationStatus`, `PlannerStatus`: state enums; `GoTo` takes a pose only; `LoadPath.path`.

### Removed

- Product types: `Poi`, `PoiArray`, `Tour`, `TourArray`, `Visitors`, `MissionStatus`,
  `SavePoi`, `SaveTour`, `DeleteById`; `SectorScan.num_sectors`.

## [0.1.1] - 2026-10-18

### Added

- CI builds and tests on ROS 2 Humble and Jazzy.
- `docs/` with a short overview.

### Changed

- README without product leftovers.

## [0.1.0] - 2026-10-18

### Added

- Split out of Molly (with the Pashupati history it grew from) as part of the Dharma stack.

### Changed

- Packages renamed `molly_*` → `dharma_*`; default paths under `~/dharma` and `~/.dharma`.
