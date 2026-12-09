<div align="center">

# dharma_interfaces

**Messages and services of the Dharma stack: typed status of every subsystem, sector scans,
paths and stop points, sites and mapping.**

[![CI](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![rosidl](https://img.shields.io/badge/rosidl-msg%20%C2%B7%20srv-22314E)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Interfaces](#interfaces) · [Conventions](#conventions) · [Build](#build)

</div>

---

Every Dharma package talks through these types; products add their own in their own package.
Definitions: [msg/](msg), [srv/](srv).

```bash
ros2 interface show dharma_interfaces/msg/ControlStatus
```

## Interfaces

**Status** (latched, enum constants in the message)

| Message              | Topic                 |                                                                                                         |
| -------------------- | --------------------- | ------------------------------------------------------------------------------------------------------- |
| `OdometryStatus`     | `odometry/status`     | INITIALIZING, OK, DEGRADED, LOST; estimator speed, tilt while still                                     |
| `TripStatus`         | `odometry/trip`       | distance, moving time, current, average and top speed since `odometry/trip_reset`                       |
| `LocalizationStatus` | `localization/status` | NONE, LOCALIZED, UNCERTAIN; source of the last correction, 1-sigma uncertainty                          |
| `MappingStatus`      | `mapping/status`      | integrated and rejected scans, grid size, known area                                                    |
| `SiteStatus`         | `site/status`         | active site, sites on the robot, map, fiducials, routes, charging point and docked pose (map poses)     |
| `PlannerStatus`      | `planner/status`      | IDLE ... ARRIVED / FAILED / CANCELLED, goal, path length, remaining, replans                            |
| `NavigationStatus`   | `navigation/status`   | INACTIVE ... GOAL_REACHED / FAILED, pause reasons, progress, cross-track error                          |
| `DockingStatus`      | `docking/status`      | IDLE, SEARCHING ... GOING, ALIGNING, PROGRAM ... DOCKED / FAILED, mode, errors, charging, charge_state  |
| `ControlStatus`      | `control/status`      | AUTO / REMOTE, docking source, e-stop and its reasons, re-arm, protective field, clearance, speed scale |
| `HealthStatus`       | `health/status`       | OK / WARN / ERROR, issues, speed scale requested from the control mux                                   |

**Data**

| Message                    |                                                                                                                          |
| -------------------------- | ------------------------------------------------------------------------------------------------------------------------ |
| `SectorScan`               | nearest obstacle per angular sector; blocked or NaN wins over `range_max`; an invalid scan is fully blocked: see the msg |
| `AvoidanceCommand`         | reactive avoidance: heading offset (rad), yaw-rate bias (rad/s), lateral bias, speed scale, emergency                    |
| `Waypoint`, `WaypointPath` | a path in the map frame (yaw in rad, `dwell_sec > 0`: stop point)                                                        |
| `StopPointEvent`           | ARRIVED, INSPECTED, DEPARTED, SKIPPED at a stop point                                                                    |
| `SiteTag`, `SiteTags`      | `site/tags` (latched): the active site's tags: frame, name, id, family, size (m), role (`dock`), map pose once surveyed  |

**Services**

| Service                                 | Server                                        |                                                       |
| --------------------------------------- | --------------------------------------------- | ----------------------------------------------------- |
| `GoTo`, `PlanPath`                      | `planner/go_to`, `planner/plan`               | plan to a pose in the map frame (and drive there)     |
| `SetPath`, `LoadPath`                   | `navigation/set_path`, `navigation/load_path` | give the follower a path or a taught route            |
| `MarkStopPoint`                         | `route/mark_stop_point`                       | stop point at the current pose while teaching a route |
| `SetMode`                               | `control/set_mode`                            | `auto` or `remote` with the operator source           |
| `ListSites`, `LoadSite`, `StartMapping` | `site/list`, `site/load`, `mapping/start`     | sites and mapping sessions                            |
| `SetChargingPoint`                      | `site/set_charging_point`                     | a map pose as the active site's charging point        |
| `SetDockPose`                           | `site/set_dock_pose`                          | a map pose as the active site's docked pose           |
| `SetTag`                                | `site/declare_tag`, `edit_tag`, `delete_tag`  | one tag of the active site, by its name (tag36h11)    |
| `LoadFile`                              | `localization/load_tags`                      | switch to a file inside the sites directory           |
| `RecordTag`                             | `localization/record_tag`                     | wait for one declared tag in view, save its map pose  |

## Conventions

- SI units, radians, REP-103 / REP-105 frames; units are written next to every field.
- States are `uint8` constants, never free strings; `message` fields are for humans only.
- No `std_srvs/SetBool` for safety actions: a default request must never release or stop
  something, so these are separate `std_srvs/Trigger` services.
- Releases follow SemVer; a breaking change bumps the minor version before 1.0 and every Dharma
  package moves with it.

## Build

```bash
cd Dharma                          # the hub workspace: the stack is in src/dharma
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to dharma_interfaces
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one folder per part in the hub:
[utils](../dharma_utils) ·
**interfaces** ·
[odometry](../../estimation/dharma_odometry) ·
[localization](../../estimation/dharma_localization) ·
[perception](../../perception/dharma_perception) ·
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

A robot runs a Dharma release (a checkout of a hub tag) with its own config folder;
every part speaks these messages and services. Releases follow SemVer, see
[CHANGELOG.md](CHANGELOG.md).

dharma_interfaces is released under the [Apache License 2.0](LICENSE).
