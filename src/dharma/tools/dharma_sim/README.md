<div align="center">

# dharma_sim

**A software-in-the-loop quadruped for the whole stack: kinematic body, ray-cast LiDAR and
drift-free odometry in a 2D world, with a demo site for end-to-end tests. No Gazebo, no GPU.**

[![CI](https://github.com/DarmawanRobotics/dharma_sim/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_sim/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Node](#node) · [Launch](#launch) · [Build](#build) · [Docs](docs/README.md)

</div>

---

A product runs its own bringup against it with `odometry:=external` and drives it like the real
robot, from navigation, the handheld or the dashboard; its end-to-end tests run the same way in
CI.

## Node

`sim_robot_node` stands in for the robot driver, the LiDAR and the odometry:

| On the robot | In the simulator |
|---|---|
| driver: `/<ns>/cmd_vel`, `/<ns>/odom`, `/<ns>/battery` | holonomic body with acceleration limits, stops when commands go stale |
| Livox Mid-360 + FAST-LIO2 | ray-cast scan at three heights; `/cloud_registered_body`, `/Odometry`, `camera_init → body` |
| URDF | `base_link → livox_frame → livox_imu_frame` |
| AprilTag localization | `/initialpose` at the true pose while `localization/status` is `none` |
| inspection at a stop point | `sim/inspect` (`std_srvs/Trigger`) answers `clear` |
| people and boxes | `sim/obstacles` (`geometry_msgs/PoseArray`, map frame) |

## Launch

```bash
ros2 launch dharma_sim sim.launch.py site:=mall_loop rviz:=true
# a person steps onto the route
ros2 topic pub --once /sim/obstacles geometry_msgs/msg/PoseArray "{poses: [{position: {x: 2.0, y: -3.0}}]}"
```

| Argument | Default | |
|---|---|---|
| `world` | [config/worlds/mall_loop.yaml](config/worlds/mall_loop.yaml) | walls, pillars, start pose |
| `robot_ns` | `robot` | driver namespace |
| `site` | `''` | draw this site (map, two POIs, tour `demo`) from the world when it has no map yet |
| `sites_dir` | `/tmp/dharma_sim/sites` | |
| `autostart` | `false` | start the route once localized |
| `rviz` | `false` | RViz with the [dharma_rviz](https://github.com/DarmawanRobotics/dharma_rviz) panels |

[config/routes/mall_loop.csv](config/routes/mall_loop.csv) is a taught route around the demo world
with one stop point.

## Build

Needs [`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces) and [`dharma_mapping`](https://github.com/DarmawanRobotics/dharma_mapping), pulled in by `deps.repos`.

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_sim.git
vcs import . < dharma_sim/deps.repos               # dharma_interfaces, dharma_mapping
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
[rviz](https://github.com/DarmawanRobotics/dharma_rviz) ·
**sim**.

A robot product pins released versions in its `.repos` file (vcstool) and passes its robot and
site values in its own parameter files, on top of the package defaults in `config/`. Releases
follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_sim is released under the [Apache License 2.0](LICENSE).
