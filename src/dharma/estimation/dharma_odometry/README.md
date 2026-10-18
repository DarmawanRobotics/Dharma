<div align="center">

# dharma_odometry

**LiDAR-inertial odometry for legged robots: FAST-LIO2 or Leg-KILO behind one launch, a start gate
that waits for a still IMU, an odometry monitor, and the route recorder for teach and repeat.**

[![CI](https://github.com/DarmawanRobotics/dharma_odometry/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_odometry/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Nodes](#nodes) · [Launch](#launch) · [Leg-KILO](#leg-kilo) · [Build](#build) · [Docs](docs/README.md)

</div>

---

The odometry publishes `camera_init → body` and `/Odometry`, starting from wherever the robot is
at launch. It drifts slowly; [dharma_localization](https://github.com/DarmawanRobotics/dharma_localization)
keeps `map → odom` on top of it. The defaults are tuned for a Livox Mid-360 indoors.

## Nodes

`odometry.launch.py` starts:

| Part | Role |
|---|---|
| estimator | `method:=fast_lio` (default), `leg_kilo` ([below](#leg-kilo)), or `external` when a simulator publishes `/Odometry` |
| `wait_still` | launch prefix of the estimator: holds its start, and every respawn, until the IMU is still and level, since both estimators take gravity and the IMU biases from their first samples |
| `odometry_monitor_node` | `odometry/status`: stale `/Odometry`, jumps, z drift on a flat floor (a tilted start), LIO speed that disagrees with the robot's own odometry (degenerate corridor, slip), restarts |
| `route_recorder_node` | records taught routes: `map → base_link` into `<site>/routes/<date>_<time>_path.csv` (`x,y,yaw_deg,dwell_sec`) |

<details>
<summary><b>Topics and services</b></summary>

| Interface | Type | |
|---|---|---|
| `/Odometry` | `nav_msgs/Odometry` | estimator, `camera_init → body` |
| `/cloud_registered_body` | `sensor_msgs/PointCloud2` | deskewed scan in `body` |
| `odometry/status` | `std_msgs/String`, latched | `initializing`, `ok`, `degraded: …`, `lost: …` |
| `odometry/restarted` | `std_msgs/Empty` | the odom frame was reset |
| `route/record` | `std_srvs/SetBool` | start / stop recording |
| `route/mark_stop_point` | `dharma_interfaces/MarkStopPoint` | stop point at the current pose |
| `route/saved` | `std_msgs/String` | path of the CSV just written |

</details>

## Launch

```bash
ros2 launch dharma_odometry odometry.launch.py                  # FAST-LIO2
ros2 launch dharma_odometry odometry.launch.py method:=leg_kilo save_map:=true
ros2 topic echo /odometry/status
```

| Argument | Default | |
|---|---|---|
| `method` | `$ODOMETRY` or `fast_lio` | `fast_lio`, `leg_kilo` or `external` |
| `save_map` | `false` | keep the map while teaching (FAST-LIO PCD, Leg-KILO backend); RAM grows |
| `record` | `true` | route recorder |
| `wait_still` | `true` | hold the estimator until the IMU is still |
| `leg_odom_topic` | `/robot/odom` | the robot's own odometry for the cross-check; `""` turns it off |
| `params_file`, `fast_lio_params_file`, `leg_kilo_config_file` | [config/](config) | a product passes its own tuned files |

## Leg-KILO

Optional: put the DarmawanRobotics fork of Leg-KILO (`legkilo`) in the workspace. The fork adds
what running headless on a robot needs: `--viewer=false`, `odom_frame` / `body_frame` (the same
frames as FAST-LIO), `publish_path: false`, `backend_enable`, the `/cloud_registered_body` output,
and `COLCON_IGNORE` on its bundled `livox_ros_driver2`. Without it everything else builds as
before.

It runs in LIO mode. KILO mode adds leg kinematics, but it needs per-foot contact forces that most
robot drivers do not publish, and the wheels of a wheel-legged robot break its static-foot
assumption. While mapping (`save_map:=true`) its backend runs: submaps, loop closure, recording.

## Build

Needs [`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces) and [`dharma_localization`](https://github.com/DarmawanRobotics/dharma_localization), pulled in by `deps.repos`. The estimator itself, `fast_lio` (FAST-LIO2, ROS 2 branch) and the Livox driver, is built from source in the same workspace.

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_odometry.git
vcs import . < dharma_odometry/deps.repos          # dharma_interfaces, dharma_localization
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one repository per part:
[interfaces](https://github.com/DarmawanRobotics/dharma_interfaces) ·
**odometry** ·
[localization](https://github.com/DarmawanRobotics/dharma_localization) ·
[perception](https://github.com/DarmawanRobotics/dharma_perception) ·
[mapping](https://github.com/DarmawanRobotics/dharma_mapping) ·
[navigation](https://github.com/DarmawanRobotics/dharma_navigation) ·
[health](https://github.com/DarmawanRobotics/dharma_health) ·
[rviz](https://github.com/DarmawanRobotics/dharma_rviz) ·
[sim](https://github.com/DarmawanRobotics/dharma_sim).

A robot product pins released versions in its `.repos` file (vcstool) and passes its robot and
site values in its own parameter files, on top of the package defaults in `config/`. Releases
follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_odometry is released under the [Apache License 2.0](LICENSE).
