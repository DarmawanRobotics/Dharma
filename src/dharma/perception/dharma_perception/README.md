<div align="center">

# dharma_perception

**What the robot sees around it: LiDAR obstacle sectors with a 360° safety scan, the camera
throttled for the AprilTag detector, and visitors tracked all the way round.**

[![CI](https://github.com/DarmawanRobotics/dharma_perception/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_perception/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Nodes](#nodes) · [Visitors](#visitors) · [Launch](#launch) · [Build](#build) · [Docs](docs/README.md)

</div>

---

## Nodes

| Node | Output |
|---|---|
| `lidar_sector_node` | `perception/sector_scan`: the nearest obstacle per angular sector over the front `fov_deg`, floor and robot body filtered out, for avoidance; `perception/safety_scan`: the same over 360° for the protective field, every sector blocked (0 m) when the LiDAR goes blind |
| `apriltag_throttle` | the camera at `rate_hz` (5) for the tag detector |
| `apriltag` (`apriltag_ros`) | tag TF frames for [dharma_localization](https://github.com/DarmawanRobotics/dharma_localization) |
| `visitor_tracker_node` | `perception/visitors`: the people around the robot from the 360° LiDAR, in front, behind and beside |

`input_type: livox` (default) reads the Livox CustomMsg straight from its serialized bytes
(~1 ms per scan) and works without the odometry; `pointcloud2` takes any LiDAR.

## Visitors

The camera only looks ahead; a Mid-360 also sees who walks behind the robot. Points in the legs
and torso band are clustered, clusters on the walls of the site map (`/map`) are dropped, and a
visitor counts once seen in `confirm_scans` scans in a row. With `use_camera_people`, people from a
camera detector on `perception/people` raise the confidence of a cluster next to them.

| Topic | Type | |
|---|---|---|
| `perception/visitors` | `dharma_interfaces/Visitors` | positions in `base_link`, `count`, `front`, `behind`, nearest distances |
| `perception/visitor_markers` | `visualization_msgs/MarkerArray` | blue in front, green behind, yellow beside |

## Launch

```bash
ros2 launch dharma_perception perception.launch.py
ros2 launch dharma_perception perception.launch.py visitors:=false draw_tags:=true
ros2 topic hz /perception/safety_scan
```

| Argument | Default | |
|---|---|---|
| `params_file` | [config/perception_params.yaml](config/perception_params.yaml) | |
| `visitors` | `true` | start `visitor_tracker_node` |
| `draw_tags` | `false` | `apriltag_draw_node` draws the detections (debug, needs that package) |

## Build

Needs [`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces), pulled in by `deps.repos`.

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_perception.git
vcs import . < dharma_perception/deps.repos        # dharma_interfaces
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one repository per part:
[interfaces](https://github.com/DarmawanRobotics/dharma_interfaces) ·
[odometry](https://github.com/DarmawanRobotics/dharma_odometry) ·
[localization](https://github.com/DarmawanRobotics/dharma_localization) ·
**perception** ·
[mapping](https://github.com/DarmawanRobotics/dharma_mapping) ·
[navigation](https://github.com/DarmawanRobotics/dharma_navigation) ·
[health](https://github.com/DarmawanRobotics/dharma_health) ·
[rviz](https://github.com/DarmawanRobotics/dharma_rviz) ·
[sim](https://github.com/DarmawanRobotics/dharma_sim).

A robot product pins released versions in its `.repos` file (vcstool) and passes its robot and
site values in its own parameter files, on top of the package defaults in `config/`. Releases
follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_perception is released under the [Apache License 2.0](LICENSE).
