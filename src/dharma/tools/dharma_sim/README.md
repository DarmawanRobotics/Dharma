# dharma_sim

[![ci](https://github.com/DarmawanRobotics/dharma_sim/actions/workflows/ci.yml/badge.svg?branch=dev)](https://github.com/DarmawanRobotics/dharma_sim/actions/workflows/ci.yml)

Dharma simulator: 2D quadruped with a ray-cast LiDAR, worlds and site fixtures for end-to-end tests. Part of **Dharma**, the robot-agnostic ROS autonomy stack behind
[Pashupati](https://github.com/DarmawanRobotics/Pashupati) and [Molly](https://github.com/DarmawanRobotics/Molly).

## Packages

| Package | Purpose |
|---|---|
| [`dharma_sim`](dharma_sim/README.md) | Dharma simulator: 2D quadruped with a ray-cast LiDAR, worlds and site fixtures for end-to-end tests |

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
