<div align="center">

# dharma_bringup

**The composition of the Dharma stack: one launch for every product.**

[![CI](https://github.com/DarmawanRobotics/dharma_bringup/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_bringup/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

</div>

---

A robot product keeps only its configuration and two thin launch files; this package starts the
stack for it. The package is empty for now.

## Build

Needs [`dharma_utils`](https://github.com/DarmawanRobotics/dharma_utils) and
[`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces), pulled in by
`deps.repos`.

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_bringup.git
vcs import . < dharma_bringup/deps.repos          # dharma_utils, dharma_interfaces
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one repository per part. Releases
follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_bringup is released under the [Apache License 2.0](LICENSE).
