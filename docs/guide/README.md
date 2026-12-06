# Dharma guide

Dharma is a robot-agnostic ROS 2 autonomy stack (Foxy, Humble and Jazzy) for legged and
wheeled service robots in public spaces: LiDAR-inertial odometry, fiducial localization, occupancy
mapping with sites, path planning and following, a safety mux with a protective field, health
monitoring, RViz panels and a simulator. Nothing in it is specific to one robot: geometry,
limits and frames come from one [robot profile](Robot-Profile.md). A product (a tour guide, an
inspection robot) is a repository made from the [template](New-Product-from-Template.md).

![Layered architecture](../diagrams/svg/layers.svg)

## Start here

| I want to                        | Read                                                                                         |
| -------------------------------- | -------------------------------------------------------------------------------------------- |
| run the stack on the simulator   | [Getting Started](Getting-Started.md)                                                        |
| understand how the parts fit     | [Architecture](Architecture.md), [Topics and Services](Topics-and-Services.md)               |
| bring Dharma up on a new robot   | [New Product from Template](New-Product-from-Template.md), [Robot Profile](Robot-Profile.md) |
| map a site and teach routes      | [Mapping and Sites](Mapping-and-Sites.md), [Localization](Localization.md)                   |
| drive to goals and follow routes | [Navigation](Navigation.md)                                                                  |
| know what keeps the robot safe   | [Safety](Safety.md)                                                                          |
| tune or diagnose a robot         | [Tuning](Tuning.md), [Health](Health.md), [Troubleshooting](Troubleshooting.md)              |
| test without hardware            | [Simulation](Simulation.md)                                                                  |
| change or extend a package       | [Contributing](Contributing.md)                                                              |
| quick answers                    | [FAQ](FAQ.md)                                                                                |

## Repositories

One repository per part, all at version 0.2.0, listed in `dharma.repos` of the hub. The import
puts each one in the folder of its layer, `src/dharma/<layer>/<repository>`:

| Repository                                                                     |                                                                                                                    | Layer        |
| ------------------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------ | ------------ |
| [Dharma](https://github.com/DarmawanRobotics/Dharma)                           | hub and template: `dharma.repos`, dev container, scripts, `robot_bringup`, the docs                                |              |
| [dharma_utils](https://github.com/DarmawanRobotics/dharma_utils)               | math, typed configuration, the robot profile, the braking model, file IO, grids, `DharmaNode`, test helpers        | `core`       |
| [dharma_interfaces](https://github.com/DarmawanRobotics/dharma_interfaces)     | typed status messages, sector scans, waypoints and the services of the stack                                       | `core`       |
| [dharma_odometry](https://github.com/DarmawanRobotics/dharma_odometry)         | FAST-LIO / Leg-KILO (or an external estimator) behind a still-start gate, and the odometry monitor                 | `estimation` |
| [dharma_localization](https://github.com/DarmawanRobotics/dharma_localization) | gravity-aligned odometry bridge, fiducial-anchored SE(2) EKF over `map -> odom`, scan matching                     | `estimation` |
| [dharma_perception](https://github.com/DarmawanRobotics/dharma_perception)     | LiDAR to front (avoidance) and 360° (safety) sector scans, fail-safe when blind; AprilTag throttle, ArUco detector | `perception` |
| [dharma_mapping](https://github.com/DarmawanRobotics/dharma_mapping)           | occupancy grids per site, crash-safe maps, sites (map, fiducials, routes), route recorder                          | `estimation` |
| [dharma_navigation](https://github.com/DarmawanRobotics/dharma_navigation)     | planner, route loader, path follower, obstacle avoidance, docking and charging; **dharma_control**: the safety mux | `navigation` |
| [dharma_bringup](https://github.com/DarmawanRobotics/dharma_bringup)           | the composition of the stack: one launch for every product, from its configuration and two thin launch files       | `system`     |
| [dharma_health](https://github.com/DarmawanRobotics/dharma_health)             | sensor rates and stamp ages, TF ages, stack states and the computer as one `HealthStatus`                          | `system`     |
| [dharma_console](https://github.com/DarmawanRobotics/dharma_console)           | menuconfig for a product's site and env files, and a live terminal monitor with a report file                      | `system`     |
| [dharma_rviz](https://github.com/DarmawanRobotics/dharma_rviz)                 | RViz panels and the robot layout                                                                                   | `tools`      |
| [dharma_sim](https://github.com/DarmawanRobotics/dharma_sim)                   | software-in-the-loop robot: kinematic body, ray-cast Mid-360, drifting odometry, scenarios                         | `tools`      |

`external.repos` of the hub adds the Livox driver and FAST-LIO (and optionally Leg-KILO).

## Documents

- **Technical manual** (architecture, models, every parameter and interface, safety case,
  traceability of every fixed defect): `docs/manual` in the hub, built with
  `make -C docs manual` into `docs/build/manual/dharma_manual.pdf`.
- **Paper** (methods and evaluation): `docs/paper`, `make -C docs paper`.
- **Diagrams**: `docs/diagrams` (draw.io sources, PDF and SVG exports).
- Each package README lists its nodes, topics and parameters.
