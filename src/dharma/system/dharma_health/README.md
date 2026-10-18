# dharma_health

[![ci](https://github.com/DarmawanRobotics/dharma_health/actions/workflows/ci.yml/badge.svg?branch=dev)](https://github.com/DarmawanRobotics/dharma_health/actions/workflows/ci.yml)

Dharma health monitor: node liveness, odometry, safety inputs, sensor rates and the computer as diagnostics. Part of **Dharma**, the robot-agnostic ROS autonomy stack behind
[Pashupati](https://github.com/DarmawanRobotics/Pashupati) and [Molly](https://github.com/DarmawanRobotics/Molly).

## Packages

| Package | Purpose |
|---|---|
| [`dharma_health`](dharma_health/README.md) | Dharma health monitor: node liveness, odometry, safety inputs, sensor rates and the computer as diagnostics |

## Build

No Dharma dependencies.

```bash
cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_health.git
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

Robot and site values do not belong here: products pass them through their own config
(`site.yaml`) on top of the defaults in each package's `config/`.

## License

Apache License 2.0, see [LICENSE](LICENSE).
