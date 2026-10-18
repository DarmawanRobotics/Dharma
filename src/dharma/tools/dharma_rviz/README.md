<div align="center">

# dharma_rviz

**RViz panels to operate and tune a Dharma robot: mission control, status, live parameter tuning
and AprilTags.**

[![CI](https://github.com/DarmawanRobotics/dharma_rviz/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_rviz/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![Qt](https://img.shields.io/badge/Qt-5-41CD52?logo=qt&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Panels](#panels) · [Usage](#usage) · [Build](#build) · [Docs](docs/README.md)

</div>

---

## Panels

Each one is added from **Panels → Add New Panel**.

| Panel | |
|---|---|
| Mission (`ControlPanel`) | localize, record a route and its stop points, load a route, start / pause / stop |
| Status (`StatusPanel`) | battery, motor temperature, driver diagnostics, `cmd_vel` |
| Tuning (`TuningPanel`) | live parameter editing with controller and algorithm selection, YAML export |
| AprilTags (`TagPanel`) | record tag poses, localize from a tag |

## Usage

[rviz/robot.rviz](rviz/robot.rviz) loads Mission, Status and Tuning with the navigation,
avoidance, route and tag markers. The robot's topics are relative; remap them to its namespace:

```bash
rviz2 -d $(ros2 pkg prefix dharma_rviz)/share/dharma_rviz/rviz/robot.rviz \
  --ros-args -r battery:=/robot/battery -r cmd_vel:=/robot/cmd_vel
```

## Build

Needs [`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces), pulled in by `deps.repos`.

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_rviz.git
vcs import . < dharma_rviz/deps.repos              # dharma_interfaces
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one repository per part:
[interfaces](https://github.com/DarmawanRobotics/dharma_interfaces) ·
[odometry](https://github.com/DarmawanRobotics/dharma_odometry) ·
[localization](https://github.com/DarmawanRobotics/dharma_localization) ·
[perception](https://github.com/DarmawanRobotics/dharma_perception) ·
[mapping](https://github.com/DarmawanRobotics/dharma_mapping) ·
[navigation](https://github.com/DarmawanRobotics/dharma_navigation) ·
[health](https://github.com/DarmawanRobotics/dharma_health) ·
**rviz** ·
[sim](https://github.com/DarmawanRobotics/dharma_sim).

A robot product pins released versions in its `.repos` file (vcstool) and passes its robot and
site values in its own parameter files, on top of the package defaults in `config/`. Releases
follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_rviz is released under the [Apache License 2.0](LICENSE).
