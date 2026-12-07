# New Product from Template

A robot product (a tour guide, an inspection robot, ...) is its own repository made from the
[Dharma hub](https://github.com/DarmawanRobotics/Dharma), which is a GitHub template. The product
holds its bringup package, its robot profile, its driver integration and its own features;
Dharma stays unchanged underneath.

## 1. Create the repository

On GitHub: **Use this template**, then:

```bash
git clone https://github.com/<owner>/<MyRobot>.git && cd <MyRobot>
scripts/init_project.py --name MyRobot --package my_robot_bringup --robot-ns my_robot --dry-run
scripts/init_project.py --name MyRobot --package my_robot_bringup --robot-ns my_robot
pre-commit run --all-files          # re-pads the tables the rename made longer
git add -A && git commit -m "chore: init from the Dharma template"
```

`init_project.py` renames the `robot_bringup` placeholder everywhere, sets the robot namespace and
the container names, removes what only the hub needs (`tooling/`, the tooling sync, the script
itself; the manual, paper, diagrams, PDFs and guide unless `--keep-docs`), resets the version to 0.1.0
and rewrites `README.md` and `CHANGELOG.md`. A long package name can push a comment or a docstring
over the line limit: `pre-commit` then names the line (ruff `E501`), shorten it by hand.

## 2. Give CI access to the stack

The stack repositories are private. The product's CI (`.github/workflows/ci.yml`) clones them with
a token that it reads from the repository secret `DHARMA_TOKEN`. Add the secret before you push
the commit of step 1, so that its CI run is green.

1. Create a **fine-grained personal access token**: your GitHub _Settings → Developer settings →
   Personal access tokens → Fine-grained tokens → Generate new token_.

   | Field             | Value                                                                                            |
   | ----------------- | ------------------------------------------------------------------------------------------------ |
   | Resource owner    | the organization that owns the stack repositories (`DarmawanRobotics`), not your own account     |
   | Repository access | _Only select repositories_: every repository of `dharma.repos`                                   |
   | Permissions       | _Repository permissions → Contents: Read-only_ (GitHub adds _Metadata: Read-only_); nothing else |
   | Expiration        | a date you put in a calendar: CI fails from that day on                                          |

   An organization can ask for approval of fine-grained tokens: an owner then approves the token
   under the organization's _Settings → Personal access tokens → Pending requests_. Until then it
   reads no private repository.

   A token made with _Only select repositories_ reads only the repositories chosen then. When
   `dharma.repos` gains a repository (`dharma_bringup` in the `system` layer, for example), add it
   to the token's repository access, or the clone of that repository fails in CI.

2. Store the token as the repository secret `DHARMA_TOKEN` of the product: _Settings → Secrets and
   variables → Actions → New repository secret_, or from a terminal:

   ```bash
   gh secret set DHARMA_TOKEN -R <owner>/<MyRobot>      # asks for the token
   ```

3. `git push`. The token is used only to clone; nothing in CI writes with it.

A stack repository needs the same secret when its CI clones other stack repositories, which is
every repository with a `deps.repos` file (all but `dharma_utils` and `dharma_interfaces`).

What a missing or wrong token looks like:

- **No secret**: the job `DHARMA_TOKEN` fails in a few seconds with the annotation
  `DHARMA_TOKEN is not set`, and the jobs that need the stack (`experiments`, `build-test`,
  `dev-image`) are skipped. GitHub may already have run CI once when it created the repository
  from the template: that run had no secret and ends this way. A pull request from a fork or from
  Dependabot never receives the secret either.
- **A token GitHub does not accept** (mistyped, expired, revoked): the step that clones the stack
  fails with

  ```
  remote: Invalid username or token. Password authentication is not supported for Git operations.
  fatal: Authentication failed for 'https://github.com/DarmawanRobotics/dharma_utils.git/'
  ```

- **A token without access to one repository** (not selected under _Repository access_, another
  resource owner, or not approved yet): the same step fails with `remote: Repository not found.`
  for that repository.

The product keeps the job `dev-image` of the hub. Its first run builds the Jazzy dev image, the
pins of `dharma.repos` and `external.repos` (FAST_LIO included) and the bringup, then runs the
tests of the stack and the bringup: about 11 to 15 minutes, less later when the image layers come
from the GitHub Actions cache. Its test step is non-blocking: a timed ROS test of the stack that
fails under the load of the runner shows as a failed step with an annotation, and the job stays
green. A Dockerfile that does not build or code that does not compile turns it red.

## 3. Describe the robot

Edit `config/robot.yaml` of the bringup package: kinematics, footprint, base height, limits and
frames ([Robot Profile](Robot-Profile.md)). The launch validates it and stops with the reason on an
unknown name or an out-of-range value. The template has no value for the body and the limits:
`robot.launch.py` does not launch until each of them is measured and written in (the error names
every missing one). `sim.launch.py` runs meanwhile on dharma_sim's simulated robot.

The template names no vendor: its LiDAR is a `pointcloud2` input with an empty `topic` and
`frame`, it lists no IMU, and its odometry is `external` (the robot's own estimator, started
outside the stack) with an empty `topic`, `world_frame` and `body_frame`. Write in what the
robot's driver and estimator publish: an empty LiDAR `topic` or `frame` stops `robot.launch.py`,
naming it. An empty odometry `topic` does not stop it: health only warns that it watches no
odometry, and localization gets no estimator frames. The template starts no camera or tag
detector (`fiducials: false` in `config/bringup.yaml`); a robot with tags sets it to `true`. A Livox LiDAR with FAST-LIO is opt-in: `type: livox_custom`, `odometry.method:
fast_lio` with `lidars` and `imu`, and `scripts/setup.sh install livox external build`
([Sensors, odometry and driver](Robot-Profile.md#sensors-odometry-and-driver)).

## 4. Connect the driver

The vendor's packages (robot driver, LiDAR driver, URDF/TF) live in their own workspace and are
started outside the Dharma stack; the stack only consumes their topics
([Vendor packages](Robot-Profile.md#vendor-packages)). The driver publishes `/<ns>/odom`,
`/<ns>/battery`, the LiDAR and IMU and the URDF TF, and subscribes `/<ns>/cmd_vel`. It must stop
on its own command timeout. Wire the hardware e-stop to `control/hw_estop` ([Safety](Safety.md)).

`robot_driver` stays empty when the driver is started elsewhere. Set, the bringup starts the
driver's `launch/bringup.launch.py` (or another file), which accepts `namespace`:

```bash
ros2 launch my_robot_bringup robot.launch.py robot_driver:=my_driver           # or ROBOT_DRIVER=...
ros2 launch my_robot_bringup robot.launch.py odometry:=external                 # fast_lio | external
```

## 5. Per-node values

`config/stack.yaml` holds only what differs from the package defaults for this robot (e.g. the
camera topics, the health topics and nodes, the field margins). `sim.launch.py` adds the
simulated robot's parameters from dharma_sim's `config/stack.yaml`, and `config/sim.yaml` (empty
in the template) what this product changes on the simulator. `test/ros/test_composition.py` fails
on an entry that equals its package default (for `sim.yaml`: the value after dharma_sim's file); an entry kept on purpose goes in its
`RESTATED_ON_PURPOSE` with the reason. Check everything on the simulator first:

```bash
ros2 launch my_robot_bringup sim.launch.py rviz:=true
```

## 6. On the robot

1. One clock for every stamp: chrony for the computers and PTP for the LiDAR
   ([Troubleshooting](Troubleshooting.md#time-synchronisation)):
   `TIME_SERVERS=<server> TIME_ALLOW=<subnet> LIDAR_IP=<ip> scripts/setup.sh install timesync ptp`.
2. Measure the braking limits ([Robot Profile](Robot-Profile.md#measure-the-braking-limits)).
3. Map the first site, record its tags, teach a route ([Mapping and Sites](Mapping-and-Sites.md)).
4. `ros2 launch my_robot_bringup robot.launch.py site:=<site>`; for boot,
   `scripts/setup.sh install service` installs a systemd unit running the bringup.
5. Pin the Dharma release tags in `dharma.repos` once the robot works.

## 7. Documentation site

`docs/site` builds the product's Markdown into a site on GitHub Pages
([docs/site/README.md](../site/README.md)): list the pro
uct's pages in `site.config.mjs`, write
its home page (`index.md`) and logo (`public/`), and turn Pages on once (Settings → Pages →
Source: GitHub Actions).

## 8. Add features

Product features live in the product: new nodes that use the Dharma interfaces (e.g. call
`planner/go_to`, listen to `navigation/stop_point` and answer the follower's inspection hook).
Algorithms that fit a Dharma family are plugins: a controller, an avoidance policy or a health
check registered through an entry point, without forking (example in the manual's development
chapter).

## 9. Products made before dharma_bringup

A product made from the template before the composition moved to
[dharma_bringup](https://github.com/DarmawanRobotics/dharma_bringup) carries its own copy in
`<package>/stack.py`, `bringup.py` and `launch_utils.py`. To move it onto `dharma_bringup`:

1. Add `dharma/system/dharma_bringup` to `dharma.repos` (as in the hub's file), add the repository
   to the access of the `DHARMA_TOKEN` token ([step 2](#2-give-ci-access-to-the-stack)), then
   `vcs import --recursive src < dharma.repos`.
2. In the bringup's `package.xml`, replace the `exec_depend` entries with
   `<exec_depend>dharma_bringup</exec_depend>` (it declares the stack packages it starts).
3. Replace `launch/robot.launch.py` and `launch/sim.launch.py` with the thin ones of the template,
   with your package name in `robot('<package>')` and `sim('<package>')`.
4. Write the namespace of your `bringup.py` (`DEFAULT_ROBOT_NS`) into `robot.driver.namespace`
   of `config/robot.yaml`, for example `namespace: my_robot`. Copy the template's
   `config/bringup.yaml` and write no `robot_ns` in it: a set `robot_ns` replaces the robot
   file's namespace.
5. Delete `<package>/stack.py`, `bringup.py`, `launch_utils.py` and `__init__.py`,
   `test/unit/test_stack.py`, `test/unit/test_bringup.py` and `test/ros/test_launch.py`; in
   `setup.py`, set `packages=[]`. Copy the template's `test/ros/test_composition.py`: its
   robot-file check takes your measured `robot.yaml`.
6. **Breaking:** the tag detector is now `dharma_bringup`'s default,
   `fiducials_detector: aruco`: it detects only the tags a site declares, so give every tag in
   each site's `tags.json` its `id`, `family` (for example `tag36h11`) and `size` (edge length in
   metres). Until every site declares its tags, set `fiducials_detector: apriltag` in
   `config/bringup.yaml` to keep `apriltag_ros`; without either, the robot sees no tag, so
   neither tag localization nor docking works.
7. If you changed your `stack.py`, add your own launch actions after `robot(...)` in your launch
   file instead: `generate_launch_description()` returns a `LaunchDescription`, and
   `add_action()` appends to it.
8. In `config/stack.yaml`, remove the entries that restate a package default:
   `test/ros/test_composition.py` names them.
9. On a robot already installed, delete the `ROBOT_NS`, `ODOMETRY` and `SITES_DIR` lines of
   `/etc/<service>/robot.env` (`scripts/setup.sh check service` names them), so the service starts
   with the launch defaults. If the maps live in `~/sites`, keep `SITES_DIR` there on purpose or
   move them to `~/dharma/map`.
10. If the robot docks, rename the docking hooks in `config/stack.yaml` (and `config/sim.yaml`, if it has them):
    `hooks.sit`, `hooks.charge` and `hooks.stand` become `hooks.engage`, `hooks.start_charge` and
    `hooks.release`, `hooks.sit_settle_sec` and `hooks.stand_settle_sec` become
    `hooks.engage_settle_sec` and `hooks.release_settle_sec`; `docking_node` refuses to start
    with an old name. Then set `docking: true` at the top of `config/bringup.yaml` (both launch
    files read it), so the stack keeps starting `docking_node` once `dharma_bringup` leaves
    docking off by default.
