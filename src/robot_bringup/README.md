# robot_bringup

The bringup of a robot on the Dharma stack: its robot profile, the per-node overrides of the
package defaults, and one launch for the whole stack (plus the same stack on the simulator).

## Files

| File                            |                                                                                                                         |
| ------------------------------- | ----------------------------------------------------------------------------------------------------------------------- |
| `config/robot.yaml`             | the robot file, `/**: ros__parameters: robot: {...}` (kinematics, footprint, limits, frames; driver, sensors, odometry) |
| `config/stack.yaml`             | per-node overrides for this robot (only what differs from the package defaults)                                         |
| `config/sim.yaml`               | on top of `stack.yaml` in `sim.launch.py` (PointCloud2 input, sim topics, no true initial pose)                         |
| `launch/robot.launch.py`        | the robot driver (optional) and the stack                                                                               |
| `launch/sim.launch.py`          | dharma_sim and the stack (odometry external, no camera)                                                                 |
| `robot_bringup/stack.py`        | the composition: package launch files, their arguments, the nodes they start                                            |
| `robot_bringup/bringup.py`      | argument validation, the robot profile check, parameter file merging                                                    |
| `robot_bringup/launch_utils.py` | the launch actions shared by both launch files                                                                          |

## Launch

```bash
ros2 launch robot_bringup robot.launch.py                                   # the stack
ros2 launch robot_bringup robot.launch.py robot_driver:=my_driver site:=lobby
ros2 launch robot_bringup robot.launch.py site:=lobby start_mapping:=true   # map a new site
ros2 launch robot_bringup sim.launch.py rviz:=true scenario:=person_crossing
```

| Argument                       | Default (env)         |                                                                                                                                                             |
| ------------------------------ | --------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `robot_params`                 | `config/robot.yaml`   | robot file (profile, driver, sensors, odometry); `sim.launch.py` without it: dharma_sim's simulated robot (`config/robot.yaml` of dharma_sim)               |
| `params_file`                  |                       | parameters on top of `config/stack.yaml`                                                                                                                    |
| `use_sim_time` / `log_level`   | / `info`              |                                                                                                                                                             |
| `robot_ns`                     | (`ROBOT_NS`)          | driver namespace, replaces `robot.driver.namespace`; empty: the robot file's (`robot`)                                                                      |
| `robot_driver`                 | (`ROBOT_DRIVER`)      | `<package>[/<file>.launch.py]` (default file `bringup.launch.py`), started with `namespace:=<namespace>`, also an empty one; empty: started elsewhere       |
| `odometry`                     | (`ODOMETRY`)          | `fast_lio`, `leg_kilo` or `external`, replaces `robot.odometry.method`; empty: the robot file's (`""`: `external`; not set: `fast_lio`) (robot launch only) |
| `site` / `sites_dir`           | (`SITE`, `SITES_DIR`) | empty: from the parameter files (or the last site)                                                                                                          |
| `start_mapping`                | `false`               | map `site` from the start when it is new (odometry keeps its map)                                                                                           |
| `fiducials`                    | `true` (sim `false`)  | camera throttle + tag detector                                                                                                                              |
| `fiducials_detector`           | `apriltag`            | `apriltag` (apriltag_ros) or `aruco` (dharma_perception `aruco_detector_node`), both publish the tags on TF                                                 |
| `camera_image` / `camera_info` |                       | empty: the perception defaults                                                                                                                              |
| `health`                       | `true`                | start the health monitor                                                                                                                                    |
| `world` / `scenario` / `rviz`  | / / `false`           | simulator only                                                                                                                                              |

What the launch does:

1. Validates every argument and the robot file (`dharma_utils.robot.RobotProfile` and the
   sensor sections of `dharma_utils.robot.sensors`: unknown names, out-of-range values, a section
   of an unlisted sensor, more than one LiDAR (merge them into one topic on the robot side),
   sections besides `/**` and `bringup`, and in `bringup` a parameter
   other than `urdf` (a string), `launch` and `run` (lists of strings) stop the launch with the
   reason); the start line names the described LiDAR and odometry method. A field that must be
   measured (`base_height`, the footprint and the limits, `bringup.MEASURED`) and is missing from
   `robot_params` stops the launch too; the error names every missing one. The driver topics
   come from `robot.driver` (a set `robot_ns` replaces its namespace, also in the robot file the
   nodes get; relative topics move with it). The launch still follows a set `odometry`: it warns when `robot_ns` or
   `robot.odometry.method` differ from the robot file (empty method equals `external`; the
   simulator's odometry is not compared), and it names every set parameter of the `bringup`
   section as not used yet (start those drivers elsewhere, e.g. with `robot_driver`). The template's
   `config/robot.yaml` has none of the measured fields, so `robot.launch.py` does not launch
   until the robot is measured; `sim.launch.py` uses dharma_sim's simulated robot unless
   `robot_params` is set.
2. `robot.launch.py` only: takes the odometry method from `robot.odometry.method` (a set
   `odometry` argument replaces it), puts its estimator preset
   (`dharma_odometry/config/presets/<method>.yaml`) under the robot file, passes the result as
   `robot_params`, and derives package parameters from the description
   (`robot_bringup/wiring.py`: health topics, rules and the estimator's TF edge, estimator, gate
   and monitor inputs, localization frames, the cloud of mapping and scan matching, perception's
   LiDAR input; table in the guide's Robot Profile page).
   A description that does not fit the preset, or lists no LiDAR or more than one, stops the launch.
3. Merges the derived parameters, `config/stack.yaml` (+ `config/sim.yaml`) and `params_file`
   into one parameter file (later wins, parameter by parameter; a file that sets a derived
   parameter is reported; a section keyed `/**/<node>` or `/<node>` is the section `<node>`),
   adds every started node to the health monitor's `nodes.expected` (names already listed there,
   e.g. the driver's, are kept) and the driver's battery
   `<battery_topic>:0.5:0` to its `sensors.topics` (unless that topic is listed already; none
   without a battery topic), and
   reports sections that match no node (typos) and `/**` parameters besides `robot.*`: Foxy
   applies a node's own section after `/**` whatever the file order, so put overrides under the
   node name.
4. Includes each package launch (`dharma_odometry`, `dharma_localization`, `dharma_perception`,
   `dharma_mapping`, `dharma_navigation`, `dharma_control`, `dharma_health`) with
   `robot_params`, the merged `params_file` and only the arguments that are set. Each include runs
   in its own launch scope: no argument of this launch leaks into a package launch (Foxy has no
   `GroupAction(forwarding=False)`: the scope unsets this launch's arguments instead).
5. Points the control mux's `cmd_vel` at the driver's `cmd_vel_topic` (the only publisher);
   navigation reads its `battery_topic` and `odom_topic`, the odometry monitor its `odom_topic`
   (relative names under the driver namespace, `/x` as written). An empty `cmd_vel_topic` stops
   the launch. An empty `odom_topic` or `battery_topic` means the driver has none: navigation
   subscribes the hidden topic `/_none/odom` or `/_none/battery`, which nothing publishes
   (navigation always subscribes both, and without the argument it would read `/odom` or
   `/battery`), the odometry monitor's speed test stays off and health watches no battery.
   The tmux layouts, which start the package launches without this launch, read the same
   values from `python3 -m robot_bringup.driver <robot file> [robot_ns]` (shell assignments).

A robot driver package provides `launch/bringup.launch.py` (or the file named) accepting
`namespace`; it publishes `/<ns>/odom`, `/<ns>/battery`, the LiDAR and IMU, the URDF TF, and
subscribes `/<ns>/cmd_vel`.

## Tests

`test/unit` (argument validation, parameter merging, the composition), `test/ros` (both launch
files against stub packages, and `ros2 launch --show-args` when installed), `test/test_style.py`.

```bash
colcon build --packages-select robot_bringup && colcon test --packages-select robot_bringup
```
