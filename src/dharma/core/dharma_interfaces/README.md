# dharma_interfaces

[![ci](https://github.com/DarmawanRobotics/dharma_interfaces/actions/workflows/ci.yml/badge.svg?branch=dev)](https://github.com/DarmawanRobotics/dharma_interfaces/actions/workflows/ci.yml)

Dharma shared ROS messages and services: navigation, planner, sites, POIs, mapping, visitors. Part of **Dharma**, the robot-agnostic ROS autonomy stack behind
[Pashupati](https://github.com/DarmawanRobotics/Pashupati) and [Molly](https://github.com/DarmawanRobotics/Molly).

Messages and services shared by the Dharma packages and the products on top of them (their
handheld gateways and dashboards included). Definitions: [msg/](msg) and [srv/](srv).

## Navigation (from Pashupati)

| Kind | Name | Used by |
|---|---|---|
| msg | `SectorScan` | lidar_sector_node → obstacle_avoidance_node, path follower, control mux |
| msg | `AvoidanceCommand` | obstacle_avoidance_node → path_follower_node |
| msg | `Waypoint`, `WaypointPath` | path_loader_node → path_follower_node |
| msg | `NavigationStatus`, `MissionStatus`, `StopPointEvent` | path_follower_node → bridge, planner, guide |
| srv | `LoadPath` | `navigation/load_path` (route CSV) |
| srv | `SetPath` | `navigation/set_path` (planned path) |
| srv | `MarkStopPoint` | `route/mark_stop_point` |
| srv | `SetMode` | `bridge/set_mode` (`auto` \| `remote`) |

## Sites, mapping and the path finder

| Kind | Name | Used by |
|---|---|---|
| msg | `Poi`, `PoiArray` | `site/pois` (latched) |
| msg | `Tour`, `TourArray` | `site/tours` (latched) |
| msg | `SiteStatus` | `site/status` (latched) |
| msg | `MappingStatus` | `mapping/status` (latched) |
| msg | `PlannerStatus` | `planner/status` (latched) |
| srv | `ListSites`, `LoadSite` | `site/list`, `site/load` |
| srv | `StartMapping` | `mapping/start` |
| srv | `SavePoi`, `SaveTour`, `DeleteById` | `site/save_poi`, `site/save_tour`, `site/delete_poi`, `site/delete_tour` |
| srv | `LoadFile` | `localization/load_tags` |
| srv | `PlanPath`, `GoTo` | `planner/plan`, `planner/go_to` |

## Guide and interaction

| Kind | Name | Used by |
|---|---|---|
| msg | `TourCommand`, `TourState` | `/tour/cmd`, `/tour/state` (latched) |
| msg | `SpeechStatus` | `interaction/speech_status` (latched) |
| msg | `Visitors` | `perception/visitors` |
| srv | `TourControl`, `GetTourState` | `/tour/control`, `/tour/get_state` |
| srv | `Say`, `Ask`, `Gesture` | `interaction/say`, `interaction/ask`, `interaction/gesture` |

The full list of topics and services is in [docs/interfaces.md](../../docs/interfaces.md).

## Build

No Dharma dependencies.

```bash
cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_interfaces.git
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

Robot and site values do not belong here: products pass them through their own config
(`site.yaml`) on top of the defaults in each package's `config/`.

## License

Apache License 2.0, see [LICENSE](LICENSE).
