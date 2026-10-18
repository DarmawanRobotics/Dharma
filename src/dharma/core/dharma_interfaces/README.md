<div align="center">

# dharma_interfaces

**Messages and services of the Dharma stack: routes and navigation status, sector scans, control
modes, sites with their POIs and tours, mapping, the path finder and visitors.**

[![CI](https://github.com/DarmawanRobotics/dharma_interfaces/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_interfaces/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![rosidl](https://img.shields.io/badge/rosidl-msg%20%C2%B7%20srv-22314E)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Interfaces](#interfaces) · [Build](#build) · [Docs](docs/README.md)

</div>

---

Every Dharma package, and the products built on them, talk through these types. Definitions are
in [msg/](msg) and [srv/](srv). Fields are only ever added, never changed or removed, so a product
can stay on an older release.

```bash
ros2 interface show dharma_interfaces/srv/GoTo
```

## Interfaces

**Navigation**

| Kind | Name | Used for |
|---|---|---|
| msg | `SectorScan` | nearest obstacle per angular sector: avoidance, path shift, protective field |
| msg | `AvoidanceCommand` | reactive avoidance steering for the path follower |
| msg | `Waypoint`, `WaypointPath` | a taught route or a planned path |
| msg | `NavigationStatus`, `MissionStatus`, `StopPointEvent` | the path follower's state, lap and stop points |
| srv | `LoadPath`, `SetPath` | `navigation/load_path` (route CSV), `navigation/set_path` (planned path) |
| srv | `MarkStopPoint` | `route/mark_stop_point` while a route is recorded |
| srv | `SetMode` | `bridge/set_mode`: `auto` or `remote` |

**Sites, mapping and the path finder**

| Kind | Name | Used for |
|---|---|---|
| msg | `Poi`, `PoiArray`, `Tour`, `TourArray` | `site/pois`, `site/tours` (latched) |
| msg | `SiteStatus`, `MappingStatus`, `PlannerStatus` | `site/status`, `mapping/status`, `planner/status` (latched) |
| srv | `ListSites`, `LoadSite`, `StartMapping` | `site/list`, `site/load`, `mapping/start` |
| srv | `SavePoi`, `SaveTour`, `DeleteById` | `site/save_poi`, `site/save_tour`, `site/delete_poi`, `site/delete_tour` |
| srv | `LoadFile` | `localization/load_tags`, `grid_mapper/save`, `grid_mapper/load` |
| srv | `PlanPath`, `GoTo` | `planner/plan`, `planner/go_to` |

**Perception**

| Kind | Name | Used for |
|---|---|---|
| msg | `Visitors` | `perception/visitors`: the people around the robot, in front and behind |

## Build

No other Dharma repository needed.

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_interfaces.git
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one repository per part:
**interfaces** ·
[odometry](https://github.com/DarmawanRobotics/dharma_odometry) ·
[localization](https://github.com/DarmawanRobotics/dharma_localization) ·
[perception](https://github.com/DarmawanRobotics/dharma_perception) ·
[mapping](https://github.com/DarmawanRobotics/dharma_mapping) ·
[navigation](https://github.com/DarmawanRobotics/dharma_navigation) ·
[health](https://github.com/DarmawanRobotics/dharma_health) ·
[rviz](https://github.com/DarmawanRobotics/dharma_rviz) ·
[sim](https://github.com/DarmawanRobotics/dharma_sim).

A robot product pins released versions in its `.repos` file (vcstool) and passes its robot and
site values in its own parameter files, on top of the package defaults in `config/`. Releases
follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_interfaces is released under the [Apache License 2.0](LICENSE).
