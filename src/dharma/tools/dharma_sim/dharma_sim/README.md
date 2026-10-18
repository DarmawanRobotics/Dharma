# dharma_sim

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

Products bring the rest: `pashupati sim.launch.py` and `molly sim.launch.py` start this launch,
their own bringup with a sim site file, and their end-to-end tests.

## Test

```bash
colcon test --packages-select dharma_sim   # world, site fixture, lint
```
