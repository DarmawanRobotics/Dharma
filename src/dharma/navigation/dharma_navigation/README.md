<div align="center">

# dharma_navigation

**Path finding and following for legged robots: A* on the site map with replanning, a holonomic
follower that slides around people (path shift), and the control mux with its protective field and
e-stop.**

[![CI](https://github.com/DarmawanRobotics/dharma_navigation/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_navigation/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Packages](#packages) · [Launch](#launch) · [Build](#build) · [Docs](docs/README.md)

</div>

---

## Packages

| Package | Nodes | |
|---|---|---|
| [`dharma_navigation`](dharma_navigation/README.md) | `planner_node`, `path_loader_node`, `path_follower_node`, `obstacle_avoidance_node` | the path finder (A* on the inflated site map, line-of-sight shortcuts, replanning around blockages), taught routes, and following: six controllers (`holonomic` by default: x, y and yaw), path shift around obstacles within a bounded offset, the final x / y / yaw approach, stop points, safety |
| [`dharma_control`](dharma_control/README.md) | `control_mux_node` | the only publisher of the robot's `cmd_vel`: AUTO (navigation) or REMOTE (handheld, dashboard), speed envelope, protective field on the 360° safety scan, latched software e-stop |

```
planner/go_to ─► planner_node ─► path_follower_node ─► bridge/nav_cmd_vel ──────┐
                       ▲                ▲                                       ├─► control_mux_node ─► cmd_vel
                     /map     perception/safety_scan     bridge/remote_cmd_vel ─┘
```

Every navigation parameter applies live (RViz Tuning panel or `ros2 param set`).

## Launch

```bash
ros2 launch dharma_control control.launch.py
ros2 launch dharma_navigation navigation.launch.py cmd_vel_topic:=/bridge/nav_cmd_vel
ros2 service call /bridge/set_mode dharma_interfaces/srv/SetMode "{mode: auto}"
ros2 service call /planner/go_to dharma_interfaces/srv/GoTo "{poi_id: fountain}"
ros2 service call /bridge/estop std_srvs/srv/SetBool "{data: true}"   # engage the e-stop
```

## Build

Needs [`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces), pulled in by `deps.repos`.

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_navigation.git
vcs import . < dharma_navigation/deps.repos        # dharma_interfaces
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
**navigation** ·
[health](https://github.com/DarmawanRobotics/dharma_health) ·
[rviz](https://github.com/DarmawanRobotics/dharma_rviz) ·
[sim](https://github.com/DarmawanRobotics/dharma_sim).

A robot product pins released versions in its `.repos` file (vcstool) and passes its robot and
site values in its own parameter files, on top of the package defaults in `config/`. Releases
follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_navigation is released under the [Apache License 2.0](LICENSE).
