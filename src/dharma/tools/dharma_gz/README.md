# dharma_gz

**The DEEP Robotics Lynx S10 Pro in Gazebo Sim (Harmonic) with the stack of the robot: the same
bringup, profile and FAST-LIO as on the S10, a mall with people who step in where the robot is,
and a judge that counts every contact.**

dharma_sim is the light software-in-the-loop robot for CI (no Gazebo, no GPU). This package is
for trials before the robot: the S10's two hemispherical heads, their blind zones and its
response to a command, so the avoidance and the controllers can be tried and compared safely.

## What runs

| On the robot                                   | In Gazebo                                                                                  |
| ---------------------------------------------- | ------------------------------------------------------------------------------------------ |
| two RoboSense Airy, merged by the vendor       | two `gpu_lidar` hemispheres (96 beams, 0-88 deg), `cloud_merge_node` -> `/LIDAR/POINTS`     |
| `s10_driver`                                   | `s10_shim_node`: `/s10/cmd_vel` (clamps, 0.15 s delay, 1.0 m/s^2), `odom`, `height`, `battery`, `charge_state` |
| the IMU on `/s10/imu`                          | the model's IMU at `imu_link`, 200 Hz, through `ros_gz_bridge`                             |
| `robot_state_publisher` (s10_description)      | the same                                                                                   |
| Dharma (`robot.launch.py`, the s10 folder)     | the same, `use_sim_time`, FAST-LIO included, plus an overlay (no dock; start origin; the robot's tuning.yaml values) |

`/LIDAR/POINTS` has the vendor's 26-byte points (`x y z intensity ring timestamp`, dense) in
`lidar_link`. The visibility masks of the folder are used, so the known-free rule sees what the
robot would; the model's U bars and legs hide the floor near the body as on the robot.

## Run

Needs Gazebo Harmonic (`ros-jazzy-ros-gz`), `s10_description` (s10_ros2), FAST_LIO (branch
`dharma`) and this workspace. **Never on the robot's network domain**: use another
`ROS_DOMAIN_ID`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` and `GZ_IP=127.0.0.1`.

```bash
export ROS_DOMAIN_ID=97 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
ros2 launch dharma_gz s10_gz.launch.py config:=/path/to/dharma_robots/s10 scenario:=nose gui:=true
ros2 run dharma_gz trial mall/routes/aisle.csv --timeout 180     # load, AUTO, start, report
```

Arguments: `scenario` (below), `gui` (the Gazebo window), `extra` (a YAML `{node: {parameter:
value}}` on top of the stack, e.g. `path_follower_node: {controller: neupan}`), `sites_dir`,
`site` (routes `aisle`: through the 1.0 m gap; `loop`: around the aisle past the benches).

Without a window the heads render offscreen (EGL). On a PC with an NVIDIA GPU the launch points
EGL at the NVIDIA driver: Mesa's EGL fails on it and the heads drop to about 2 Hz. A 2.5 MB cloud
does not fit FastDDS's default 512 KB shared memory segment: give the run a profile with a bigger
one (`segment_size` 64 MB), or the cloud goes over UDP loopback and arrives at 4-7 Hz.

## Scenarios

People are visual only (the LiDARs see them, the physics never pushes the robot with them); a
walker's clock starts when the robot passes its trigger, so the meeting happens wherever the
robot is in time.

| Scenario   | What happens                                                                 |
| ---------- | ---------------------------------------------------------------------------- |
| `nose`     | someone steps in front of the robot and stands at its nose 15 s, then leaves  |
| `standing` | a child stands on the route, a person beside it                              |
| `oncoming` | two people walk the route toward the robot                                   |
| `crossing` | two people cross the aisle just ahead of the robot                           |
| `blocked`  | two people stand in the 1.0 m gap 20 s                                        |
| `follow`   | someone follows the robot closely; a foot beside the route                   |
| `mixed`    | five people walking about the aisle                                          |

The judge (`/sim/judge`, `~/.dharma/gz/judge.json`) gives the contacts (the S10's hull, guard
tips included, against each person's circle), near misses (within 0.10 m), the least clearance
and the distance travelled; `trial` adds the follower's states and messages, stops and seconds
spent reversing.
