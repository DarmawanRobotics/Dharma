# robot_bringup

The bringup of a robot on the Dharma stack: its robot profile, the per-node overrides of the
package defaults, and two thin launch files. The composition of the stack (which package launch
files start, with which arguments, the checks at launch) is in
[dharma_bringup](../dharma/system/dharma_bringup); its README lists every
launch argument and what the launch does.

## Files

| File                           |                                                                                                                            |
| ------------------------------ | -------------------------------------------------------------------------------------------------------------------------- |
| `config/robot.yaml`            | the robot profile, `/**: ros__parameters: robot: {...}` (kinematics, footprint, limits, frames; driver, sensors, odometry) |
| `config/stack.yaml`            | per-node overrides for this robot (only what differs from the package defaults)                                            |
| `config/sim.yaml`              | in `sim.launch.py`, on top of dharma_sim's `config/stack.yaml` (empty: the template changes nothing)                       |
| `config/bringup.yaml`          | this product's defaults of the launch arguments, for example `fiducials_detector`                                          |
| `launch/robot.launch.py`       | `dharma_bringup.launch.robot('robot_bringup')`: the robot driver (optional) and the stack                                  |
| `launch/sim.launch.py`         | `dharma_bringup.launch.sim('robot_bringup')`: dharma_sim and the stack (odometry external)                                 |
| `test/ros/test_composition.py` | the launch files, the node names of the composition and the shipped files against the stack                                |
| `test/ros/test_sim_bringup.py` | the whole stack on the simulator: every node up, its outputs flowing end to end                                            |

## Launch

```bash
ros2 launch robot_bringup robot.launch.py                                   # the stack
ros2 launch robot_bringup robot.launch.py robot_driver:=my_driver site:=lobby
ros2 launch robot_bringup robot.launch.py site:=lobby start_mapping:=true   # map a new site
ros2 launch robot_bringup sim.launch.py rviz:=true scenario:=person_crossing
ros2 launch robot_bringup robot.launch.py --show-args                       # every argument
```

The template's `config/robot.yaml` has no value for the fields that must be measured
(`base_height`, the footprint and the limits): `robot.launch.py` stops and names every missing one
until the robot is measured; `sim.launch.py` uses dharma_sim's simulated robot unless
`robot_params` is set.

The robot file also describes the robot driver (namespace and topics), the sensors and where
odometry comes from (`robot.driver`, `robot.sensors`, `robot.odometry`; see the guide's Robot
Profile page). `robot.launch.py` derives the package parameters from that description. A
description that does not fit the estimator preset, or that
lists no LiDAR or more than one, stops the launch.

Precedence of an argument, first wins: the command line, a set environment variable (`robot`
only), `config/bringup.yaml`, the default of `dharma_bringup`. The driver namespace is
`robot.driver.namespace` of the robot file; `config/bringup.yaml` sets no `robot_ns`, because a
set `robot_ns` replaces the robot file's namespace. The boot service
(`scripts/setup.sh install service`) reads `/etc/<service>/robot.env`, which sets only
`ROBOT_DRIVER` and `SITE` (empty counts as unset): the namespace and the odometry come from the
robot file and the sites directory from the launch defaults. `scripts/setup.sh check service`
warns when that file sets `ROBOT_NS`, `ODOMETRY` or `SITES_DIR`.

## Tests

`test/ros/test_composition.py` needs the built stack (`colcon build`): the launch files declare
the arguments of `dharma_bringup`, every node the composition starts or configures is a node of
its package (`dharma.console` entry points), the shipped files configure only known nodes and set
nothing that equals the package default (except `RESTATED_ON_PURPOSE`), and `robot.launch.py`
takes `config/robot.yaml` or names every measured field it does not set: the template's file
stops the launch, a product's measured file passes. No shipped file sets `tag.frame`, `tag.frames`
or `ids`: a site's `tags.json` names the tags. The simulator checks read the files that
`dharma_bringup` merges for `sim.launch.py` (the product's `config/stack.yaml`, then
dharma_sim's `config/stack.yaml`, then `config/sim.yaml`); without dharma_sim, or with a dharma_sim
that ships no `config/stack.yaml`, they are skipped and the robot checks still run.
`test/ros/test_sim_bringup.py` brings the whole stack up: it runs `sim.launch.py rviz:=false`
once (HOME, ROS logs and sites in a temporary directory, on the caller's `ROS_DOMAIN_ID`) and
waits, at most 40 s per check, for every node in the graph, the driver's and the estimator's
odometry, `localization/status` past `NONE` with TF map -> odom -> base_link,
`perception/sector_scan` with a range, `health/status` not `ERROR` and, after
`navigation/stop`, a command of `control_mux_node` on the driver's cmd_vel. A node that exits
fails it. Topics and frames come from dharma_sim's robot file and the merged stack files. It
needs the built stack and dharma_sim (skipped without them) and takes about 6 s.
`test/test_style.py` checks the package conventions.

```bash
colcon build --packages-up-to robot_bringup && colcon test --packages-select robot_bringup
```
