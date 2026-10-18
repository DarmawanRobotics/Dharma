<div align="center">

# dharma_health

**One health signal for the whole robot: node liveness, odometry and safety state, sensor rates and
the computer (temperature, CPU, GPU, RAM, disk), as JSON and diagnostics.**

[![CI](https://github.com/DarmawanRobotics/dharma_health/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_health/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Node](#node) · [Launch](#launch) · [Build](#build) · [Docs](docs/README.md)

</div>

---

## Node

`health_monitor_node` watches what the robot depends on and says when something is off:

- **Sensor rates**: every `topic:min_hz` in `topics` is subscribed raw, cheap even for point
  clouds; below 80 % of the minimum is an issue.
- **Computer**: the hottest thermal zone, memory, free disk, load, CPU and the Jetson GPU.
- **Nodes**: every name in `expected_nodes` must run once `startup_grace_sec` has passed.
- **Robot state**: lost or degraded odometry, a stale protective-field scan and an engaged e-stop
  are errors: the robot cannot work like this.

| Topic | Type | |
|---|---|---|
| `health/status` | `std_msgs/String` (JSON, latched) | `level` (`ok`, `warn`, `error`), `issues`, sensor rates, odometry, localization, field, e-stop, temperature, CPU, GPU, RAM, disk |
| `health/diagnostics` | `diagnostic_msgs/DiagnosticArray` | one status per check (`rqt_robot_monitor`) |

<details>
<summary><b>Parameters</b></summary>

| Parameter | Default | |
|---|---|---|
| `robot_ns` | `robot` | fills `{robot_ns}` in `topics` |
| `topics` | see the file | `topic:min_hz` entries |
| `expected_nodes` | `[""]` | nodes that must run, set by the product's bringup |
| `max_cpu_temp_c`, `max_memory_percent`, `min_disk_free_gb` | `85.0`, `92.0`, `5.0` | issue thresholds |
| `startup_grace_sec`, `publish_hz` | `30.0`, `1.0` | |

All of them: [config/health_params.yaml](config/health_params.yaml).

</details>

## Launch

```bash
ros2 launch dharma_health health.launch.py
ros2 topic echo /health/status
```

## Build

No other Dharma repository needed.

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_health.git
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
**health** ·
[rviz](https://github.com/DarmawanRobotics/dharma_rviz) ·
[sim](https://github.com/DarmawanRobotics/dharma_sim).

A robot product pins released versions in its `.repos` file (vcstool) and passes its robot and
site values in its own parameter files, on top of the package defaults in `config/`. Releases
follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_health is released under the [Apache License 2.0](LICENSE).
