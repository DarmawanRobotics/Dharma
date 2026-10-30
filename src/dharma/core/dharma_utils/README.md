<div align="center">

# dharma_utils

**The shared toolbox of the Dharma stack: math, typed configuration, the robot profile, one
safety model, logging, TF and node helpers.**

[![CI](https://github.com/DarmawanRobotics/dharma_utils/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_utils/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

</div>

---

Everything outside `dharma_utils.ros` and `dharma_utils.testing` is plain Python and numpy, so
the algorithms of every package are unit-tested without ROS. It runs on ROS 2 Foxy (Python 3.8),
Humble and Jazzy: modules start with `from __future__ import annotations` (configuration hints
such as `tuple[str, ...]` and `float | None` are resolved on 3.8 too), and rclpy / launch
differences go through `dharma_utils.ros.compat` and `dharma_utils.ros.launch`, never through
checks of `ROS_DISTRO`.

## Modules

| Module    |                                                                                                                                                                                                                                                                                                  |
| --------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `math`    | angles, quaternions (x, y, z, w), SE(3) 4x4 transforms, `Pose2D` (SE(2), compose with `@`), filters (`Ema`, `SlewLimiter`, `RateMeter`, `Cusum`, `Hold`), `clamp` (NaN-safe), chi-square gates, `default_rng` / `default_rngs` (numpy 1.14+)                                                     |
| `config`  | configuration as frozen dataclasses: `param(default, doc=, unit=, min=, max=, choices=, live=)`, `nested(...)`, `build()` validates and raises `ConfigError`                                                                                                                                     |
| `robot`   | `RobotProfile`: kinematics, base height, footprint, motion limits, frames, shared by every node as the `robot.*` parameters                                                                                                                                                                      |
| `safety`  | one braking model `d = v t_r + v^2 / 2a`, swept clearance of the footprint along a translation and around a rotation, `SectorScan` semantics (blocked sectors are obstacles)                                                                                                                     |
| `io`      | atomic writes with `.bak`, tolerant JSON reads, path guards against traversal, route CSV, site layout and fiducial files                                                                                                                                                                         |
| `grid`    | grid geometry, distance and likelihood fields, correlative scan-to-map matching with covariance                                                                                                                                                                                                  |
| `plugins` | `Registry`: named implementations of an interface, extensible through entry points                                                                                                                                                                                                               |
| `log`     | structured logging (`log.info('scan', points=n)`, `throttle=`, `once=`, `event()`), colored console through loguru, rotated JSON lines files with `DHARMA_LOG_DIR`                                                                                                                               |
| `ros`     | `DharmaNode` (typed parameters with live validation, logger, TF on `/tf` also in a namespace, guarded timers, shutdown hooks), `run()`, QoS profiles, message conversions, validated PointCloud2, markers, diagnostics; `ros.compat` and `ros.launch` hide the Foxy / Humble / Jazzy differences |
| `testing` | in-process node tests (`Spinner`, `Collector`, `wait_for`) and `check_package` (module size, pure `core/`, no shadowed Node members)                                                                                                                                                             |

## Example

```python
from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.config import param
from dharma_utils.ros import DharmaNode, run


@dataclass(frozen=True)
class GreeterConfig:
    rate: float = param(1.0, min=0.1, max=50.0, unit='Hz', live=False)
    name: str = param('world', doc='who to greet')


class GreeterNode(DharmaNode):
    def __init__(self):
        super().__init__('greeter')
        self.config = self.declare_config(GreeterConfig)
        self.robot = self.declare_robot()
        self.every(1.0 / self.config.rate, self.tick)

    def tick(self):
        self.log.info('hello', name=self.config.name, robot=self.robot.name, throttle=5.0)


def main():
    run(GreeterNode)
```

`ros2 param set /greeter name dharma` applies live; `rate` is read-only after start; a value
outside its range is rejected with the reason.

On SIGINT / SIGTERM `run()` stops the executor first (no timer fires and nothing is taken any
more; running callbacks get 2 s to finish), then runs the shutdown hooks while ROS still works
(their last publications go out), then destroys the node. A signal only sets a flag while the
node spins, so a second Ctrl-C (terminal and launch) is absorbed; publications from other
threads after `destroy_node()` are dropped instead of raising `InvalidHandle`. The first signal
also arms an exit deadline (`run(..., exit_deadline_sec=8.0)`): a node still alive then (stuck in
a callback, a shutdown hook or a thread the interpreter waits for) prints the stack of every
thread to stderr and exits with 1, before ros2 launch would SIGKILL it without a trace.

## Build

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_utils.git
cd ~/ws && rosdep install --from-paths src --ignore-src -y
sudo apt install python3-loguru      # optional: colored console and compressed log rotation
                                     # (Foxy / Ubuntu 20.04: pip3 install loguru)
colcon build && colcon test
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack, see
[DarmawanRobotics/Dharma](https://github.com/DarmawanRobotics/Dharma) for the architecture,
the workspace template and the documentation.

dharma_utils is released under the [Apache License 2.0](LICENSE).
