# dharma_navigation

[![ci](https://github.com/DarmawanRobotics/dharma_navigation/actions/workflows/ci.yml/badge.svg?branch=dev)](https://github.com/DarmawanRobotics/dharma_navigation/actions/workflows/ci.yml)

Dharma navigation: A* path planner with replanning, holonomic path follower, obstacle avoidance. Part of **Dharma**, the robot-agnostic ROS autonomy stack behind
[Pashupati](https://github.com/DarmawanRobotics/Pashupati) and [Molly](https://github.com/DarmawanRobotics/Molly).

## Packages

| Package | Purpose |
|---|---|
| [`dharma_control`](dharma_control/README.md) | Dharma control mux: auto/remote arbitration, speed envelope, protective field and latched software e-stop |
| [`dharma_navigation`](dharma_navigation/README.md) | Dharma navigation: A* path planner with replanning, holonomic path follower, obstacle avoidance |

## Build

Needs [`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces) (`vcs import src < deps.repos`).

```bash
cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_navigation.git
vcs import . < dharma_navigation/deps.repos
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

Robot and site values do not belong here: products pass them through their own config
(`site.yaml`) on top of the defaults in each package's `config/`.

## License

Apache License 2.0, see [LICENSE](LICENSE).
