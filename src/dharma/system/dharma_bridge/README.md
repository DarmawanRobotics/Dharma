<div align="center">

# dharma_bridge

**The robot side of the handheld teleop protocol v2: sealed UDP sessions with the
DharmaController app, as one remote source of the control mux.**

[![CI](https://github.com/DarmawanRobotics/dharma_bridge/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_bridge/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Status](#status) · [Build](#build) · [Docs](docs/README.md)

</div>

---

## Status

Work in progress. The package is an empty skeleton; the protocol codec, the session and the node
follow in small steps.

## Build

Needs [`dharma_utils`](https://github.com/DarmawanRobotics/dharma_utils) and
[`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces), pulled in by
`deps.repos`.

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_bridge.git
vcs import . < dharma_bridge/deps.repos          # dharma_utils, dharma_interfaces
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one repository per part:
[utils](https://github.com/DarmawanRobotics/dharma_utils) ·
[interfaces](https://github.com/DarmawanRobotics/dharma_interfaces) ·
[odometry](https://github.com/DarmawanRobotics/dharma_odometry) ·
[localization](https://github.com/DarmawanRobotics/dharma_localization) ·
[perception](https://github.com/DarmawanRobotics/dharma_perception) ·
[mapping](https://github.com/DarmawanRobotics/dharma_mapping) ·
[navigation](https://github.com/DarmawanRobotics/dharma_navigation) ·
[health](https://github.com/DarmawanRobotics/dharma_health) ·
[console](https://github.com/DarmawanRobotics/dharma_console) ·
**bridge** ·
[rviz](https://github.com/DarmawanRobotics/dharma_rviz) ·
[sim](https://github.com/DarmawanRobotics/dharma_sim).

A robot product pins released versions in its `.repos` file (vcstool) and passes its robot and
site values in its own parameter files, on top of the package defaults in `config/`. Releases
follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_bridge is released under the [Apache License 2.0](LICENSE).
