# dharma_rviz

[![ci](https://github.com/DarmawanRobotics/dharma_rviz/actions/workflows/ci.yml/badge.svg?branch=dev)](https://github.com/DarmawanRobotics/dharma_rviz/actions/workflows/ci.yml)

Dharma RViz panels: control, status, tags, tuning and teleop. Part of **Dharma**, the robot-agnostic ROS autonomy stack behind
[Pashupati](https://github.com/DarmawanRobotics/Pashupati) and [Molly](https://github.com/DarmawanRobotics/Molly).

RViz panels for operating and tuning the robot, each addable from **Panels → Add New Panel**.

## Panels

| Panel | |
|---|---|
| Mission (`ControlPanel`) | localize, record route and stop points, load route, start / stop / pause |
| Status (`StatusPanel`) | battery, motor temperature, driver diagnostics, cmd_vel |
| Tuning (`TuningPanel`) | live parameter editing with controller / algorithm selection and YAML export |
| AprilTags (`TagPanel`) | record tag poses, localize from a tag |

## Usage

`rviz/robot.rviz` loads Mission, Status and Tuning with the navigation, avoidance, route and tag
markers. Robot topics are relative; remap them on the command line, e.g.
`rviz2 -d robot.rviz --ros-args -r battery:=/robot/battery -r cmd_vel:=/robot/cmd_vel`.

## Build

Needs [`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces) (`vcs import src < deps.repos`).

```bash
cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_rviz.git
vcs import . < dharma_rviz/deps.repos
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

Robot and site values do not belong here: products pass them through their own config
(`site.yaml`) on top of the defaults in each package's `config/`.

## License

Apache License 2.0, see [LICENSE](LICENSE).
