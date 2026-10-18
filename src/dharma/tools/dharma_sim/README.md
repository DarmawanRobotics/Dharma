# dharma_sim

[![ci](https://github.com/DarmawanRobotics/dharma_sim/actions/workflows/ci.yml/badge.svg?branch=dev)](https://github.com/DarmawanRobotics/dharma_sim/actions/workflows/ci.yml)

Dharma simulator: 2D quadruped with a ray-cast LiDAR, worlds and site fixtures for end-to-end tests. Part of **Dharma**, the robot-agnostic ROS autonomy stack behind
[Pashupati](https://github.com/DarmawanRobotics/Pashupati) and [Molly](https://github.com/DarmawanRobotics/Molly).

Software-in-the-loop quadruped: no Gazebo, no GPU. One Python node holds a 2D world, a kinematic
body and a ray-cast LiDAR, and stands in for the robot driver, the LiDAR and the odometry. A
product runs its whole stack against it (`odometry:=external`) and tests it end to end.

## Nodes

| Node | Purpose |
|---|---|
| `sim_robot_node` | the simulated robot, see the table below |

| On the robot | In `sim_robot_node` |
|---|---|
| driver: `/<ns>/cmd_vel` → motion, `/<ns>/odom`, `/<ns>/battery` | holonomic body with acceleration limits; stops when commands are older than `cmd_timeout_sec` |
| Livox Mid-360 + FAST-LIO2 | ray-cast scan at three heights; `/cloud_registered_body`, `/Odometry` and `camera_init → body` (drift-free) |
| URDF | `base_link → livox_frame → livox_imu_frame` |
| AprilTag localization | `/initialpose` at the true pose whenever `localization/status` is `none` |
| stop-point hook of routes | `sim/inspect` (`std_srvs/Trigger`) answers `clear` |
| people and boxes | `sim/obstacles` (`geometry_msgs/PoseArray`, map frame) |

## Launch

```bash
ros2 launch dharma_sim sim.launch.py                    # the simulated robot alone
ros2 launch dharma_sim sim.launch.py site:=mall_loop    # also draw the demo site
```

| Argument | Default | |
|---|---|---|
| `world` | `config/worlds/mall_loop.yaml` | walls, pillars, start pose |
| `robot_ns` | `robot` | driver namespace |
| `autostart` | `false` | start the route once localized |
| `site` | `''` | draw this site (map, two POIs, tour `demo`) from the world if it has no map yet |
| `sites_dir` | `/tmp/dharma_sim/sites` | |
| `rviz` | `false` | RViz with the `dharma_rviz` panels |

`config/routes/mall_loop.csv` is a taught route around the demo world (one stop point).

Products bring the rest: their `sim.launch.py` (e.g. `ros2 launch pashupati sim.launch.py`) starts this launch,
their own bringup with a sim site file, and their end-to-end tests.

## Test

```bash
colcon test --packages-select dharma_sim   # world, site fixture, lint
```

## Build

Needs [`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces), [`dharma_mapping`](https://github.com/DarmawanRobotics/dharma_mapping) (`vcs import src < deps.repos`).

```bash
cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_sim.git
vcs import . < dharma_sim/deps.repos
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

Robot and site values do not belong here: products pass them through their own config
(`site.yaml`) on top of the defaults in each package's `config/`.

## License

Apache License 2.0, see [LICENSE](LICENSE).
