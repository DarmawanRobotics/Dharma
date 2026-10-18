<div align="center">

# dharma_localization

**`map → odom` from fiducial markers: AprilTags in view localize the robot on its map and correct
the drift, with per-site tag files, an RViz pose estimate and new-map origins.**

[![CI](https://github.com/DarmawanRobotics/dharma_localization/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_localization/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Node](#node) · [Launch](#launch) · [Build](#build) · [Docs](docs/README.md)

</div>

---

A map's frame is the frame its tags were recorded in: a tag in view puts the robot back on that
map wherever it starts. Any marker detector works as long as it puts the marker frames on TF
(`apriltag_ros` today, ArUco next).

```
map → odom → camera_init → body → base_link
```

## Node

`localization_node` bridges the LiDAR-inertial odometry into this tree (`odom → camera_init` and
`body → base_link`, static, from the URDF's `base_link → livox_imu_frame`) and keeps `map → odom`
right: a planar (x, y, yaw) correction set from a tag, an RViz *2D Pose Estimate*, or the current
pose taken as the origin of a new map. It is republished on `/tf` at `map_odom_hz` (REP-105), so
every correction reaches the other nodes at once.

| Interface | Type | |
|---|---|---|
| `localization/start` | `std_srvs/Trigger` | localize from a visible tag |
| `localization/record_tags` | `std_srvs/Trigger` | average the map pose of the visible tags and save them into the active tags file |
| `localization/load_tags` | `dharma_interfaces/LoadFile` | switch the tags file (one per site); `create` starts an empty one |
| `localization/assume_origin` | `std_srvs/Trigger` | the current pose becomes the map origin |
| `localization/reset` | `std_srvs/Trigger` | forget `map → odom`, localize again |
| `localization/status` | `std_msgs/String`, latched | `none`, `tag:<frame>`, `pose_estimate`, `origin` |
| `localization/pose` | `geometry_msgs/PoseStamped` | `map → base_link` at `pose_hz` while localized |
| `localization/tag_markers` | `visualization_msgs/MarkerArray`, latched | the known tags |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | RViz pose estimate |

<details>
<summary><b>Parameters</b></summary>

| Parameter | Default | |
|---|---|---|
| `tags_config_file` | `""` | tags file at start |
| `auto_localize_on_start` | `true` | retry tag localization every second until it succeeds, also after `load_tags` and `reset` |
| `assume_start_origin` | `false` | the start pose is the map origin, no tag needed |
| `tag_frames` | `[base_map, charging_dock]` | the tag TF frames `record_tags` looks for |
| `auto_correct_period_sec` | `0.0` | > 0: correct the drift from any visible tag every N s |
| `max_correction_m`, `max_correction_deg` | `0.5`, `15.0` | larger automatic corrections are rejected |
| `map_odom_hz`, `pose_hz` | `20.0`, `10.0` | |

All of them: [config/localization_params.yaml](config/localization_params.yaml).

</details>

## Launch

```bash
ros2 launch dharma_localization localization.launch.py tags_config_file:=<site>/tags.json
ros2 service call /localization/start std_srvs/srv/Trigger
ros2 topic echo /localization/status
```

## Build

Needs [`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces), pulled in by `deps.repos`.

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_localization.git
vcs import . < dharma_localization/deps.repos      # dharma_interfaces
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one repository per part:
[interfaces](https://github.com/DarmawanRobotics/dharma_interfaces) ·
[odometry](https://github.com/DarmawanRobotics/dharma_odometry) ·
**localization** ·
[perception](https://github.com/DarmawanRobotics/dharma_perception) ·
[mapping](https://github.com/DarmawanRobotics/dharma_mapping) ·
[navigation](https://github.com/DarmawanRobotics/dharma_navigation) ·
[health](https://github.com/DarmawanRobotics/dharma_health) ·
[rviz](https://github.com/DarmawanRobotics/dharma_rviz) ·
[sim](https://github.com/DarmawanRobotics/dharma_sim).

A robot product pins released versions in its `.repos` file (vcstool) and passes its robot and
site values in its own parameter files, on top of the package defaults in `config/`. Releases
follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_localization is released under the [Apache License 2.0](LICENSE).
