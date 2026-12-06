<div align="center">

# dharma_interfaces

**Messages and services of the Dharma stack: typed status of every subsystem, sector scans,
paths and stop points, sites and mapping.**

[![CI](https://github.com/DarmawanRobotics/dharma_interfaces/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_interfaces/actions/workflows/ci.yml)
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
| `SiteStatus`         | `site/status`         | active site, sites on the robot, map, fiducials, routes                                                 |
| `PlannerStatus`      | `planner/status`      | IDLE ... ARRIVED / FAILED / CANCELLED, goal, path length, remaining, replans                            |
| `NavigationStatus`   | `navigation/status`   | INACTIVE ... GOAL_REACHED / FAILED, pause reasons, progress, cross-track error                          |
| `DockingStatus`      | `docking/status`      | IDLE, SEARCHING ... DOCKED / FAILED, tag visibility, errors to the dock, attempt, charging              |
| `ControlStatus`      | `control/status`      | AUTO / REMOTE, docking source, e-stop and its reasons, re-arm, protective field, clearance, speed scale |
| `HealthStatus`       | `health/status`       | OK / WARN / ERROR, issues, speed scale requested from the control mux                                   |

**Data**

| Message                    |                                                                                                                                                                                                                                                                                             |
| -------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `SectorScan`               | nearest obstacle per angular sector; `ranges <= BLOCKED` or NaN means blocked or unknown and is an obstacle at the robot, tested first and winning over `range_max`; a scan with `range_max <= 0`, `angle_increment <= 0` or empty `ranges` is invalid and must be treated as fully blocked |
| `AvoidanceCommand`         | reactive avoidance: heading offset (rad), yaw-rate bias (rad/s), lateral bias, speed scale, emergency                                                                                                                                                                                       |
| `Waypoint`, `WaypointPath` | a path in the map frame (yaw in rad, `dwell_sec > 0`: stop point)                                                                                                                                                                                                                           |
| `StopPointEvent`           | ARRIVED, INSPECTED, DEPARTED, SKIPPED at a stop point                                                                                                                                                                                                                                       |
| `SiteTag`, `SiteTags`      | `site/tags` (latched): tags declared by the active site, each with frame, id, family, size (m) and role (`dock`)                                                                                                                                                                            |

**Services**

| Service                                 | Server                                        |                                                       |
| --------------------------------------- | --------------------------------------------- | ----------------------------------------------------- |
| `GoTo`, `PlanPath`                      | `planner/go_to`, `planner/plan`               | plan to a pose in the map frame (and drive there)     |
| `SetPath`, `LoadPath`                   | `navigation/set_path`, `navigation/load_path` | give the follower a path or a taught route            |
| `MarkStopPoint`                         | `route/mark_stop_point`                       | stop point at the current pose while teaching a route |
| `SetMode`                               | `control/set_mode`                            | `auto` or `remote` with the operator source           |
| `ListSites`, `LoadSite`, `StartMapping` | `site/list`, `site/load`, `mapping/start`     | sites and mapping sessions                            |
| `LoadFile`                              | `localization/load_tags`                      | switch to a file inside the sites directory           |

## Conventions

- SI units, radians, REP-103 / REP-105 frames; units are written next to every field.
- States are `uint8` constants, never free strings; `message` fields are for humans only.
- No `std_srvs/SetBool` for safety actions: a default request must never release or stop
  something, so these are separate `std_srvs/Trigger` services.
- Releases follow SemVer; a breaking change bumps the minor version before 1.0 and every Dharma
  package moves with it.

## Build

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_interfaces.git
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack, see
[DarmawanRobotics/Dharma](https://github.com/DarmawanRobotics/Dharma) for the architecture,
the workspace template and the documentation.

dharma_interfaces is released under the [Apache License 2.0](LICENSE).
