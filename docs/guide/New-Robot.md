# New Robot

A robot runs three things, each kept apart:

| What                      | Where                                                                                                                          |
| ------------------------- | ------------------------------------------------------------------------------------------------------------------------------ |
| the Dharma stack          | its own workspace: a clone of the [Dharma hub](https://github.com/DarmawanRobotics/Dharma) at a release tag, built with colcon |
| the vendor's packages     | their own workspace: robot driver, LiDAR driver, URDF/TF, started outside the stack                                            |
| the robot's configuration | one folder: `robot.yaml`, `bringup.yaml`, `stack.yaml`, `sim.yaml`, `sites/`                                                   |

One launch takes the folder and starts the whole stack for that robot:

```bash
ros2 launch dharma_bringup robot.launch.py config:=<folder>            # the robot
ros2 launch dharma_bringup sim.launch.py config:=<folder> rviz:=true   # the same stack on the simulator
```

`config` defaults to the environment variable `DHARMA_ROBOT_CONFIG`. The other launch arguments
are those of [dharma_bringup](../../src/dharma/system/dharma_bringup) (`robot_driver`, `site`,
`start_mapping`, `odometry`, `fiducials`, `docking`, ...; `--show-args` lists them).

## 1. The config folder

The config folders live in [dharma_robots](https://github.com/DarmawanRobotics/dharma_robots), a
private repository with one folder per robot; its CI checks every folder. The hub carries one
example, [robots/example](../../robots/example), with the same files and comments.
`scripts/new_robot.py` writes a new folder from it:

```bash
git clone https://github.com/DarmawanRobotics/dharma_robots.git
python3 Dharma/scripts/new_robot.py my_robot --namespace my_robot --out dharma_robots
python3 Dharma/scripts/check_robot.py dharma_robots/my_robot            # exit 0: no problems
python3 Dharma/scripts/check_robot.py --strict dharma_robots/my_robot   # exit 0: ready to launch
```

| File           |                                                                                                                         |
| -------------- | ----------------------------------------------------------------------------------------------------------------------- |
| `robot.yaml`   | the robot profile (`/**: ros__parameters: robot: ...`), validated at launch; the only required file                     |
| `bringup.yaml` | this robot's defaults of the launch arguments, for example `fiducials`, `docking`; a `sim:` block for `sim.launch.py`   |
| `stack.yaml`   | per-node overrides of the package defaults for this robot                                                               |
| `sim.yaml`     | this robot's changes on the simulator, over dharma_sim's `config/stack.yaml`                                            |
| `sites/`       | the robot's sites (maps, tags, routes): the sites directory of `robot.launch.py` unless `bringup.yaml` sets `sites_dir` |

`scripts/check_robot.py <folder>` exits 0 when the folder has no problems and 1 with the reasons
otherwise. Exit 0 does not mean the robot launches yet: it also lists the fields still pending
(not measured, no LiDAR topic or frame, the odometry of an external estimator), and
`robot.launch.py` stops until that list is empty. `--strict` counts the pending fields as
problems; a folder that passes it is ready for the robot. With the stack built and sourced the
check is the one of the launch (`dharma_bringup.check`: also `bringup.yaml` and the node sections
of `stack.yaml` and `sim.yaml`). Without it, as in the CI of dharma_robots, the check is
structural only: the files parse and `robot.yaml` holds a valid robot block; `bringup.yaml` and
the node sections are not checked there.

## 2. Describe the robot

Edit `robot.yaml`: kinematics, footprint, base height, limits and frames
([Robot Profile](Robot-Profile.md)). The launch validates it and stops with the reason on an
unknown name or an out-of-range value. The example has no value for the body and the limits:
`robot.launch.py` does not launch until each of them is measured and written in (the error names
every missing one). `sim.launch.py` runs meanwhile on dharma_sim's simulated robot.

The example names no vendor: its LiDAR is a `pointcloud2` input with an empty `topic` and
`frame`, it lists no IMU, and its odometry is `external` (the robot's own estimator, started
outside the stack) with an empty `topic`, `world_frame` and `body_frame` and `rate_hz: 0.0`. Write
in what the robot's driver and estimator publish: an empty LiDAR `topic` or `frame` stops
`robot.launch.py`, naming it, and so does an empty odometry `world_frame` or `body_frame`
(`mode: bridge`) or a `rate_hz` of 0: without them health watches no odometry rate and
localization gets no estimator frames. An empty odometry `topic` is the driver's `odom_topic`
(it stops the launch only when that is empty too). A robot that must run without them sets
`odometry.watch: false`, an explicit opt-out that the launch logs; health reports the standing
warning `odometry:unwatched` while it then watches no odometry
([Unwatched odometry](Robot-Profile.md#unwatched-odometry)). `sim.launch.py` needs none of these
fields: the simulated robot supplies the odometry. The example starts no camera or tag detector
(`fiducials: false` in `bringup.yaml`); a robot with tags sets it to `true`. A Livox LiDAR with
FAST-LIO is opt-in: `type: livox_custom`, `odometry.method: fast_lio` with `lidars` and `imu`,
and `scripts/setup.sh install livox external build` in the Dharma workspace
([Sensors, odometry and driver](Robot-Profile.md#sensors-odometry-and-driver)). Another LiDAR
(RoboSense, Velodyne, Ouster) runs FAST-LIO as a `pointcloud2` LiDAR with a FAST-LIO file of its
own in `odometry.params_file`, and `scripts/setup.sh install fast_lio build` builds FAST-LIO
without the Livox driver or Livox-SDK2
([FAST-LIO with a LiDAR that is not a Livox](Robot-Profile.md#fast-lio-with-a-lidar-that-is-not-a-livox)).

`stack.yaml` holds only what differs from the package defaults for this robot (e.g. the camera
topics, the health topics and nodes, the field margins). `sim.launch.py` adds the simulated
robot's parameters from dharma_sim's `config/stack.yaml`, then `sim.yaml` (empty in the example)
with what this robot changes on the simulator. `bringup.yaml` sets the launch argument defaults;
the command line and a set environment variable win over it.

## 3. The Dharma workspace

Clone the hub at a release tag and build it; this workspace holds the stack and nothing of the
robot:

```bash
git clone --branch v0.4.0 https://github.com/DarmawanRobotics/Dharma.git ~/dharma && cd ~/dharma
scripts/setup.sh install          # tools, rosdep, colcon build
source install/setup.bash
```

Do not edit the stack in place: a fix goes into Dharma, and the robot takes the next release. To
move to another release, check out its tag, rebuild, and check the robot on the simulator before
the robot:

```bash
git fetch --tags && git checkout v0.5.0 && scripts/setup.sh install build
```

## 4. The vendor workspace

The vendor's packages (robot driver, LiDAR driver, URDF/TF) live in their own workspace and are
started outside the Dharma stack; the stack only consumes their topics
([Vendor packages](Robot-Profile.md#vendor-packages)). The robot driver meets the
[Driver Contract](Driver-Contract.md): it subscribes `/<ns>/cmd_vel` and stops on its own command
timeout, publishes `/<ns>/odom`, `/<ns>/battery` and `/<ns>/diagnostics`, and offers the
`stand_up`, `sit_down`, `emergency_stop` and `control_right` services. The vendor's navigation
and remote are disabled: DharmaController talks to dharma_bridge only; list the driver services
the app offers in `stack.yaml` under `bridge_node` as `commands.robot_commands`. Known drivers are
[l1w_ros2](https://github.com/DarmawanRobotics/l1w_ros2) (Genisom L1W),
[s10_ros2](https://github.com/DarmawanRobotics/s10_ros2) (DEEP Lynx S10) and
[m20s_ros2](https://github.com/DarmawanRobotics/m20s_ros2) (DEEP Lynx M20 S). Check a running
driver with `scripts/check_driver.py --namespace <ns>`. Wire the robot's hardware e-stop to
`control/hw_estop` ([Safety](Safety.md)).

`robot_driver` stays empty when the driver is started elsewhere. Set, the bringup starts the
driver's `launch/bringup.launch.py` (or another file), which accepts `namespace`; source the
vendor workspace first and the Dharma one last, so the stack's packages win (the boot service
does the same with `VENDOR_SETUP`):

```bash
ros2 launch dharma_bringup robot.launch.py config:=<folder> robot_driver:=my_driver   # or ROBOT_DRIVER=...
ros2 launch dharma_bringup robot.launch.py config:=<folder> odometry:=external        # fast_lio | external
```

## 5. Check on the simulator first

```bash
ros2 launch dharma_bringup sim.launch.py config:=dharma_robots/my_robot rviz:=true
```

The simulator takes the folder's `bringup.yaml`, `stack.yaml` and `sim.yaml` on dharma_sim's
simulated robot, so it runs before the real robot is measured ([Simulation](Simulation.md)).

## 6. On the robot

1. One clock for every stamp: chrony for the computers and PTP for the LiDAR
   ([Troubleshooting](Troubleshooting.md#time-synchronisation)):
   `TIME_SERVERS=<server> TIME_ALLOW=<subnet> LIDAR_IP=<ip> scripts/setup.sh install timesync ptp`.
2. Measure the braking limits with `scripts/brake_test.py`
   ([Robot Profile](Robot-Profile.md#measure-the-braking-limits)) and write them into
   `robot.yaml`.
3. Map the first site, record its tags, teach a route ([Mapping and Sites](Mapping-and-Sites.md)):
   `ros2 launch dharma_bringup robot.launch.py config:=<folder> site:=<site> start_mapping:=true`.
   The sites are written into the folder's `sites/`; keep them in dharma_robots with the robot.
4. `ros2 launch dharma_bringup robot.launch.py config:=<folder> site:=<site>`.
5. For boot, `scripts/setup.sh install service` installs `dharma.service`, which runs
   `robot.launch.py` with the folder: `/etc/dharma/robot.env` holds `DHARMA_ROBOT_CONFIG`,
   `VENDOR_SETUP` (the vendor workspace's `setup.bash`, sourced before Dharma's) and
   `ROBOT_DRIVER`, `SITE` when set. Give both paths at install, written as absolute paths:
   `DHARMA_ROBOT_CONFIG=~/dharma_robots/my_robot VENDOR_SETUP=~/vendor_ws/install/setup.bash scripts/setup.sh install service`.
   `scripts/setup.sh check service` names a missing folder or setup file.
6. Move to a new Dharma release ([step 3](#3-the-dharma-workspace)), check it on the simulator,
   then on the robot.

## 7. Add features

Robot features live outside the stack: new nodes in their own package that use the Dharma
interfaces (e.g. call `planner/go_to`, listen to `navigation/stop_point` and answer the
follower's inspection hook). Algorithms that fit a Dharma family are plugins: a controller, an
avoidance policy or a health check registered through an entry point, without forking (example
in the manual's development chapter).

## Products made from the template

Until the config folder, the hub was a GitHub template: a product was a repository made from it
with its own bringup package (`config/*.yaml` and two thin launch files), a copy of the stack in
`src/dharma` and `scripts/update_stack.sh`. Such a product keeps working with its own copy:
`dharma_bringup`'s `config:=` also takes a package name and then reads that package's
`config/`. To move it to the config folder:

1. Put its `config/robot.yaml`, `bringup.yaml`, `stack.yaml` and `sim.yaml` into a new folder of
   dharma_robots (`scripts/new_robot.py` gives the layout), with its sites in `sites/`.
   `scripts/check_robot.py <folder>` must pass.
2. Build Dharma from a release tag in its own workspace ([step 3](#3-the-dharma-workspace)).
3. Launch `dharma_bringup`'s `robot.launch.py` and `sim.launch.py` with `config:=<folder>`. On an
   installed robot, run `DHARMA_ROBOT_CONFIG=<folder> scripts/setup.sh install service` from
   the new Dharma workspace: it disables the old `robot_bringup.service` and writes
   `dharma.service`; a new `/etc/dharma/robot.env` keeps the values of
   `/etc/robot_bringup/robot.env` (`ROBOT_DRIVER`, `SITE`, `ROS_DOMAIN_ID`, ...), with this
   computer's `ROS_DISTRO` and the paths given at install. Delete
   `/etc/systemd/system/robot_bringup.service` and `/etc/robot_bringup/` once the new service
   runs.
4. Drop the bringup package, the `src/dharma` copy and `scripts/update_stack.sh`. Features of
   the product stay in their own packages.

A product older than dharma_bringup (its own `stack.py`, `bringup.py` and `launch_utils.py`)
needs no step of its own: its `config/` files go into the folder as above, its Python modules
and launch files are dropped with the package. Write the namespace of its `bringup.py`
(`DEFAULT_ROBOT_NS`) into `robot.driver.namespace` of `robot.yaml` and no `robot_ns` into
`bringup.yaml`. Then check the files against the breaking entries of the
[CHANGELOG](../../CHANGELOG.md) since its version:

- The tag detector is `fiducials_detector: aruco`: it detects only the tags a site declares, so
  give every tag in each site's `tags.json` its `id`, `family` (for example `tag36h11`) and
  `size` (edge length in metres), or set `fiducials_detector: apriltag` in `bringup.yaml` until
  every site declares its tags. Without either the robot sees no tag.
- The docking hooks `hooks.sit`, `hooks.charge`, `hooks.stand`, `hooks.sit_settle_sec` and
  `hooks.stand_settle_sec` are `hooks.engage`, `hooks.start_charge`, `hooks.release`,
  `hooks.engage_settle_sec` and `hooks.release_settle_sec` (`docking_node` refuses an old name);
  a robot that docks sets `docking: true` in `bringup.yaml`.
- `stack.yaml` holds no entry that restates a package default.
- `/etc/<service>/robot.env` sets no `ROBOT_NS`, `ODOMETRY` or `SITES_DIR`
  (`scripts/setup.sh check service` names them).
