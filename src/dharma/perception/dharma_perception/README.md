# dharma_perception

[![ci](https://github.com/DarmawanRobotics/dharma_perception/actions/workflows/ci.yml/badge.svg?branch=dev)](https://github.com/DarmawanRobotics/dharma_perception/actions/workflows/ci.yml)

Dharma perception: LiDAR sectors and safety scan, AprilTag detection, 360-degree visitor tracking. Part of **Dharma**, the robot-agnostic ROS autonomy stack behind
[Pashupati](https://github.com/DarmawanRobotics/Pashupati) and [Molly](https://github.com/DarmawanRobotics/Molly).

## Packages

| Package | Purpose |
|---|---|
| [`dharma_perception`](dharma_perception/README.md) | Dharma perception: LiDAR sectors and safety scan, AprilTag detection, 360-degree visitor tracking |

## Build

Needs [`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces) (`vcs import src < deps.repos`).

```bash
cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_perception.git
vcs import . < dharma_perception/deps.repos
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

Robot and site values do not belong here: products pass them through their own config
(`site.yaml`) on top of the defaults in each package's `config/`.

## License

Apache License 2.0, see [LICENSE](LICENSE).
