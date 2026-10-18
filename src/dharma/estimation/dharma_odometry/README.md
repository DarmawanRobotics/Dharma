# dharma_odometry

[![ci](https://github.com/DarmawanRobotics/dharma_odometry/actions/workflows/ci.yml/badge.svg?branch=dev)](https://github.com/DarmawanRobotics/dharma_odometry/actions/workflows/ci.yml)

Dharma odometry: LiDAR-inertial odometry wrappers (FAST-LIO2, Leg-KILO), odometry monitor and route recorder. Part of **Dharma**, the robot-agnostic ROS autonomy stack behind
[Pashupati](https://github.com/DarmawanRobotics/Pashupati) and [Molly](https://github.com/DarmawanRobotics/Molly).

## Packages

| Package | Purpose |
|---|---|
| [`dharma_odometry`](dharma_odometry/README.md) | Dharma odometry: LiDAR-inertial odometry wrappers (FAST-LIO2, Leg-KILO), odometry monitor and route recorder |

## Build

Needs [`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces), [`dharma_localization`](https://github.com/DarmawanRobotics/dharma_localization) (`vcs import src < deps.repos`).

```bash
cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_odometry.git
vcs import . < dharma_odometry/deps.repos
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

Robot and site values do not belong here: products pass them through their own config
(`site.yaml`) on top of the defaults in each package's `config/`.

## License

Apache License 2.0, see [LICENSE](LICENSE).
