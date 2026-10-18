# dharma_rviz

[![ci](https://github.com/DarmawanRobotics/dharma_rviz/actions/workflows/ci.yml/badge.svg?branch=dev)](https://github.com/DarmawanRobotics/dharma_rviz/actions/workflows/ci.yml)

Dharma RViz panels: control, status, tags, tuning and teleop. Part of **Dharma**, the robot-agnostic ROS autonomy stack behind
[Pashupati](https://github.com/DarmawanRobotics/Pashupati) and [Molly](https://github.com/DarmawanRobotics/Molly).

## Packages

| Package | Purpose |
|---|---|
| [`dharma_rviz`](dharma_rviz/README.md) | Dharma RViz panels: control, status, tags, tuning and teleop |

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
