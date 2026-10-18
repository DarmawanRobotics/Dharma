# dharma_mapping

[![ci](https://github.com/DarmawanRobotics/dharma_mapping/actions/workflows/ci.yml/badge.svg?branch=dev)](https://github.com/DarmawanRobotics/dharma_mapping/actions/workflows/ci.yml)

Dharma mapping: live occupancy grid from LiDAR and site manager (maps, tags, POIs, tours, routes per site). Part of **Dharma**, the robot-agnostic ROS autonomy stack behind
[Pashupati](https://github.com/DarmawanRobotics/Pashupati) and [Molly](https://github.com/DarmawanRobotics/Molly).

## Packages

| Package | Purpose |
|---|---|
| [`dharma_mapping`](dharma_mapping/README.md) | Dharma mapping: live occupancy grid from LiDAR and site manager (maps, tags, POIs, tours, routes per site) |

## Build

Needs [`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces) (`vcs import src < deps.repos`).

```bash
cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_mapping.git
vcs import . < dharma_mapping/deps.repos
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

Robot and site values do not belong here: products pass them through their own config
(`site.yaml`) on top of the defaults in each package's `config/`.

## License

Apache License 2.0, see [LICENSE](LICENSE).
