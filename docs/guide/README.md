# Dharma guide

Dharma is a robot-agnostic ROS 2 autonomy stack (Foxy, Humble and Jazzy) for legged and
wheeled service robots in public spaces: LiDAR-inertial odometry, fiducial localization, occupancy
mapping with sites, path planning and following, a safety mux with a protective field, health
monitoring, RViz panels and a simulator. Nothing in it is specific to one robot: geometry,
limits and frames come from one [robot profile](Robot-Profile.md). A robot (a tour guide, an
inspection robot) runs the stack as released with one config folder of its own
([New Robot](New-Robot.md)).

![Layered architecture](../diagrams/svg/layers.svg)

## Start here

| I want to                        | Read                                                                            |
| -------------------------------- | ------------------------------------------------------------------------------- |
| run the stack on the simulator   | [Getting Started](Getting-Started.md)                                           |
| understand how the parts fit     | [Architecture](Architecture.md), [Topics and Services](Topics-and-Services.md)  |
| bring Dharma up on a new robot   | [New Robot](New-Robot.md), [Robot Profile](Robot-Profile.md)                    |
| write or check a robot driver    | [Driver Contract](Driver-Contract.md)                                           |
| map a site and teach routes      | [Mapping and Sites](Mapping-and-Sites.md), [Localization](Localization.md)      |
| drive to goals and follow routes | [Navigation](Navigation.md)                                                     |
| know what keeps the robot safe   | [Safety](Safety.md)                                                             |
| tune or diagnose a robot         | [Tuning](Tuning.md), [Health](Health.md), [Troubleshooting](Troubleshooting.md) |
| test without hardware            | [Simulation](Simulation.md)                                                     |
| change or extend a package       | [Contributing](Contributing.md)                                                 |
| quick answers                    | [FAQ](FAQ.md)                                                                   |

## Repositories

One repository holds the hub and the stack, all at version 0.4.0. The robot config folders are
in dharma_robots, one per robot. Each stack package is in the folder of its layer under
`src/dharma`:

| Package                                                                |                                                                                                                         | Folder                           |
| ---------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------- | -------------------------------- |
| [Dharma](https://github.com/DarmawanRobotics/Dharma)                   | the hub: dev container, scripts, the example robot config folder `robots/example`, the docs, `external.repos`           | the root                         |
| [dharma_robots](https://github.com/DarmawanRobotics/dharma_robots)     | private: one config folder per robot, each checked by its CI with `scripts/check_robot.py`                              | its own repository               |
| [dharma_utils](../../src/dharma/core/dharma_utils)                     | math, typed configuration, the robot profile, the braking model, file IO, grids, `DharmaNode`, test helpers             | `core/dharma_utils`              |
| [dharma_interfaces](../../src/dharma/core/dharma_interfaces)           | typed status messages, sector scans, waypoints and the services of the stack                                            | `core/dharma_interfaces`         |
| [dharma_odometry](../../src/dharma/estimation/dharma_odometry)         | FAST-LIO (or an external estimator) behind a still-start gate, and the odometry monitor                                 | `estimation/dharma_odometry`     |
| [dharma_localization](../../src/dharma/estimation/dharma_localization) | gravity-aligned odometry bridge, fiducial-anchored SE(2) EKF over `map -> odom`, scan matching                          | `estimation/dharma_localization` |
| [dharma_mapping](../../src/dharma/estimation/dharma_mapping)           | occupancy grids per site, crash-safe maps, sites (map, fiducials, routes), route recorder                               | `estimation/dharma_mapping`      |
| [dharma_perception](../../src/dharma/perception/dharma_perception)     | LiDAR to front (avoidance) and 360° (safety) sector scans, fail-safe when blind; AprilTag throttle, ArUco detector      | `perception/dharma_perception`   |
| [dharma_navigation](../../src/dharma/navigation/dharma_navigation)     | planner, route loader, path follower, obstacle avoidance, docking and charging                                          | `navigation/dharma_navigation`   |
| [dharma_control](../../src/dharma/navigation/dharma_control)           | the safety mux: the only `cmd_vel`, e-stop, protective field, speed scale                                               | `navigation/dharma_control`      |
| [dharma_neupan](../../src/dharma/navigation/dharma_neupan)             | NeuPAN as the path controller `neupan` (omni robots); NeuPAN, PyTorch and cvxpy optional, installed with pip            | `navigation/dharma_neupan`       |
| [dharma_bringup](../../src/dharma/system/dharma_bringup)               | the composition of the stack: `robot.launch.py` and `sim.launch.py`, one launch for every robot, from its config folder | `system/dharma_bringup`          |
| [dharma_health](../../src/dharma/system/dharma_health)                 | sensor rates and stamp ages, TF ages, stack states and the computer as one `HealthStatus`                               | `system/dharma_health`           |
| [dharma_console](../../src/dharma/system/dharma_console)               | menuconfig for a robot's site and env files, and a live terminal monitor with a report file                             | `system/dharma_console`          |
| [dharma_bridge](../../src/dharma/system/dharma_bridge)                 | the robot side of the handheld teleop protocol: sealed UDP sessions with the DharmaController app                       | `system/dharma_bridge`           |
| [dharma_rviz](../../src/dharma/tools/dharma_rviz)                      | RViz panels and the robot layout                                                                                        | `tools/dharma_rviz`              |
| [dharma_sim](../../src/dharma/tools/dharma_sim)                        | software-in-the-loop robot: kinematic body, ray-cast Mid-360, drifting odometry, scenarios                              | `tools/dharma_sim`               |

The packages were separate repositories until 0.3.0; those are archived and their history is in
this one. `external.repos` adds the Livox driver and FAST-LIO (opt-in).

## Documents

- **Technical manual** (architecture, models, every parameter and interface, safety case,
  traceability of every fixed defect): `docs/manual` in the hub, built with
  `make -C docs manual` into `docs/build/manual/dharma_manual.pdf`.
- **Paper** (methods and evaluation): `docs/paper`, `make -C docs paper`.
- **Diagrams**: `docs/diagrams` (draw.io sources, PDF and SVG exports).
- Each package README lists its nodes, topics and parameters.
