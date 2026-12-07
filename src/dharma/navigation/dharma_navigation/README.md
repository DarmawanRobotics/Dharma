<div align="center">

# dharma_navigation

**Path finding and following for legged and wheeled robots: an A\* planner with an oriented
footprint check and replanning, taught routes, a path follower that slides around people, and the
control mux with its protective field and e-stop.**

[![CI](https://github.com/DarmawanRobotics/dharma_navigation/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_navigation/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Packages](#packages) · [Launch](#launch) · [Build](#build) · [Docs](docs/README.md)

</div>

---

## Packages

| Package                                            | Nodes                                                                                               |                                                                                                                                                                                                                                                                         |
| -------------------------------------------------- | --------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`dharma_navigation`](dharma_navigation/README.md) | `planner_node`, `path_loader_node`, `path_follower_node`, `obstacle_avoidance_node`, `docking_node` | A\* on the site map with radii and an oriented footprint check from the robot profile, replanning; taught routes; following with six controllers, path shift, stop points, pause reasons and a safety supervisor; reactive avoidance; docking onto a tag-marked charger |
| [`dharma_control`](dharma_control/README.md)       | `control_mux_node`                                                                                  | the only publisher of the robot's `cmd_vel`: AUTO (navigation) or REMOTE (operator sources), speed envelope, protective field on the 360° safety scan, latched e-stop with hardware input                                                                               |

```
planner/go_to ─► planner_node ─► path_follower_node ─► control/nav_cmd_vel ──────────────┐
                       ▲                ▲   ▲                                            ├─► control_mux_node ─► cmd_vel
                     /map   perception/safety_scan   control/status ◄─┐   control/remote/<source>/cmd_vel ─┘
                                                                       └──── (e-stop, mode)
```

Geometry, kinematics, limits and frames come from the shared `robot.*` parameters (the product's
robot params file); nothing robot-specific is in the code. The nodes that move the robot (the
mux, the path follower, docking) refuse to start until that file sets the body
(`robot.base_height`, `robot.footprint.*`) and the limits (`robot.limits.*`), and name each
field that is missing. Navigation never publishes the robot's
`cmd_vel`: the follower writes `control/nav_cmd_vel`, docking writes `control/dock_cmd_vel`, and
the follower pauses itself while `control/status` reports the e-stop (sticky, cleared by
`navigation/resume`) or REMOTE mode.

## Launch

```bash
ros2 launch dharma_control control.launch.py robot_params:=<robot.yaml>
ros2 launch dharma_navigation navigation.launch.py robot_params:=<robot.yaml>
ros2 service call /control/set_mode dharma_interfaces/srv/SetMode "{mode: auto}"
ros2 service call /planner/go_to dharma_interfaces/srv/GoTo "{x: 8.0, y: 4.0, yaw: 1.57}"
ros2 service call /control/estop/engage std_srvs/srv/Trigger    # engage the e-stop
ros2 service call /docking/dock std_srvs/srv/Trigger            # dock onto the charger in view
```

## Build

Needs [`dharma_utils`](https://github.com/DarmawanRobotics/dharma_utils) and
[`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces), pulled in by
`deps.repos`.

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_navigation.git
vcs import . < dharma_navigation/deps.repos        # dharma_utils, dharma_interfaces
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test && colcon test-result --verbose
```

Lint and format run through pre-commit (`ruff`, `prettier`, `clang-format`, shellcheck), the same
hooks as CI: `pip install pre-commit && pre-commit install`.

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one repository per part:
[utils](https://github.com/DarmawanRobotics/dharma_utils) ·
[interfaces](https://github.com/DarmawanRobotics/dharma_interfaces) ·
[odometry](https://github.com/DarmawanRobotics/dharma_odometry) ·
[localization](https://github.com/DarmawanRobotics/dharma_localization) ·
[perception](https://github.com/DarmawanRobotics/dharma_perception) ·
[mapping](https://github.com/DarmawanRobotics/dharma_mapping) ·
**navigation** ·
[health](https://github.com/DarmawanRobotics/dharma_health) ·
[console](https://github.com/DarmawanRobotics/dharma_console) ·
[rviz](https://github.com/DarmawanRobotics/dharma_rviz) ·
[sim](https://github.com/DarmawanRobotics/dharma_sim).

A robot product pins released versions in its `.repos` file (vcstool) and passes its robot and
site values in its own parameter files, on top of the package defaults in `config/`. Releases
follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_navigation is released under the [Apache License 2.0](LICENSE).
