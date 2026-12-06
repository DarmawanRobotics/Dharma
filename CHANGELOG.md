# Changelog

All notable changes to the Dharma template. Format: [Keep a Changelog](https://keepachangelog.com),
versions follow [SemVer](https://semver.org).

## [Unreleased]

### Added

- `dharma_bringup` in `dharma.repos`, in the `system` layer: the composition of the stack as its
  own package, which the template's thin launch files will use next. The guide's repository table
  lists it, and the token step of the product guide says that a token made for selected
  repositories needs every new repository of `dharma.repos` added.
- A dead-code check in the `experiments` job: `experiments/test/test_dead_code.py` fails when a
  public `dharma_utils` name (the `__all__` of its subpackages) has no caller in the stack, the
  bringup, the experiments or the scripts. A check inside `dharma_utils` cannot see the other
  repositories. Only a file that imports the name from `dharma_utils` (or from a module that
  imported it from there) counts as a caller, so `node.get_logger()` is no caller of
  `log.get_logger`. `common/dead_code.py` lists the names kept on purpose (`ALLOWED`, each with
  its reader or tracked pull request) and the dead names that still wait for their removal from
  `dharma_utils` (`REMOVE`, T9); an entry that gains a caller or leaves `__all__` fails the check.
- Health watches the driver's battery: the bringup adds `/<robot_ns>/battery:0.5:0` to the
  health monitor's `sensors.topics` (unless the stack file lists that topic already; a stack file
  without `sensors.topics` keeps `dharma_health`'s default lidar and odometry topics), so a driver
  that does not publish its battery is a warning (`sensor:/<robot_ns>/battery`, full speed)
  instead of navigation's battery handling staying silent.
- `dharma_console` in `dharma.repos`: menuconfig for a product's site and env files from the
  nodes' typed parameters, and a live terminal monitor of the stack with a report file.
- Documentation site: `docs/site` builds the guide, the READMEs and the PDFs into a VitePress
  site (search, dark mode, sidebar, edit links to the Markdown) published to GitHub Pages by
  `.github/workflows/docs.yml`; the Markdown in the repository stays the one source. Products
  copy the kit and set their own `site.config.mjs` and home page.
- Time synchronisation: `scripts/timesync.sh` (also `scripts/setup.sh install timesync ptp`).
  chrony makes the system clock follow `TIME_SERVERS` and serves the robot's other computers
  (`TIME_ALLOW`); `ptp4l` as PTP master on the LiDAR's interface (`LIDAR_IP` / `PTP_IFACE`)
  makes a Mid-360 stamp with the same clock. `check` reports the offset and the PTP master.
  The robot's `config/stack.yaml` turns on health's `clock:ntp` check (off in `sim.yaml`).
  Troubleshooting has a time synchronisation section; Getting Started, Health and the README
  point to it, and the manual has it in the health chapter (section 10.3). Manual PDF rebuilt.
- Docking and charging: dharma_navigation's `docking_node` in the bringup (centre on the dock
  tag, walk in, sit, start charging, undock); `config/stack.yaml` has its hook placeholders for
  the robot driver, `config/sim.yaml` points them at dharma_sim's dock station, so
  `docking/dock` works on the simulator (mall_loop: `charging_dock` on the west wall).
- Bringup argument `fiducials_detector` (`apriltag` | `aruco`): ArUco markers through
  dharma_perception's `aruco_detector_node`, same TF frames.
- Manual: docking and charging (tag geometry, dock estimate, control law, states, the field
  clearance), the ArUco detector, the simulator's dock, the macOS dev container; reference
  tables regenerated (they also lacked the 0.2 guard and field parameters). Paper: docking in
  the architecture and the limitations, still 8 pages. PDFs rebuilt.
- `scripts/dev.sh doctor`: Docker, compose, memory, CPUs, architecture and GitHub access.
- Foxy support next to Humble and Jazzy: dev container (`dev-foxy`, ports 5903 / 6082 on
  localhost, `.devcontainer/foxy/`), `scripts/dev.sh --distro foxy`, `scripts/setup.sh` on
  Ubuntu 20.04 (distribution from `/opt/ros` or the Ubuntu release; loguru from pip there).
- CI: Foxy in the stack build matrix (frozen image: fresh ROS apt key, end-of-life rosdep
  data, loguru from pip); scripts and experiments jobs on Python 3.8.
- Bringup: a launch warning for `/**` parameters besides `robot.*` (Foxy applies a node's own
  section after `/**`).
- Experiments: E5, backing up after the inspection at a stop point that faces a wall (360° scan,
  `inspection.reverse_distance_m` 1 m; no back-up, free, a person behind); E1 also with
  `field.human_speed` 0 (the braking model alone).
- CI: the job `DHARMA_TOKEN` stops a run without the secret `DHARMA_TOKEN` in a few seconds,
  with the reason and a link, and the jobs that clone the private stack do not start. Before,
  they failed in `git clone` with an authentication error. `tooling/ci-package.yml` has the same
  job for the stack repositories that have a `deps.repos`. The guide (New Product from Template,
  section 2) and the README say what the token is, where it is stored and what a missing or a
  wrong one looks like; the README of a new product points there.
- CI: the job `dev-image` builds the Jazzy dev image from `docker/Dockerfile` and runs
  `scripts/dev.sh import`, `up`, `build` and `test` in it: the pinned set of `dharma.repos` and
  `external.repos` is built and the tests of the stack and the bringup run. Before, no job built
  the Dockerfile or the third-party code (this is how a FAST_LIO that did not compile on Jazzy
  got in), the hub ran the tests of the bringup only and `dev.sh` got a syntax check. The image
  layers are kept in the GitHub Actions cache (`.github/compose.ci.yaml`). The container starts
  without the VNC desktop (`VNC=0`), which would take CPU from the timed ROS tests. The test step
  is non-blocking, because some timed ROS tests of the stack still fail under the load of a CI
  runner. A push builds the pins of `dharma.repos`; on a pull request a stack branch of the same
  name replaces only a branch version, never a tag or a commit. The guide (New Product from
  Template) says what the job does in a product and how long it takes.

### Changed

- `docs/guide/Robot-Profile.md` says that a node that commands motion (`control_mux_node`,
  `path_follower_node`, `docking_node`) started without the bringup refuses a missing measured
  field too (dharma_navigation #19), instead of claiming that it falls back to a placeholder.
- Docking by its neutral names (dharma_navigation #16): the template's `config/sim.yaml` sets
  `hooks.engage`, `hooks.start_charge`, `hooks.stop_charge` and `hooks.release` instead of
  `hooks.sit`, `hooks.charge` and `hooks.stand`, which now stop `docking_node` at start, and keeps
  `charge.confirm_timeout_sec: 30.0` since the package default is 0 (dharma_navigation #14).
  `config/bringup.yaml` turns docking on for the simulator (`sim: {docking: true}`), so the sim
  keeps docking once dharma_bringup turns it off by default. A test of the template rejects an old
  hook name in the shipped files, and one checks that simulator docking has a charging
  confirmation; the check that docking is on in the simulator runs in the template only, so a
  product may turn it off. The Navigation and Getting Started guides name the state
  ENGAGING, the new hooks and the optional charging confirmation.
- The template's `config/stack.yaml` holds only what differs from the package defaults:
  `remote_sources`, `nodes.expected: [""]`, the docking section (`tag.frame`, `goal.distance` and
  the `hooks.*` placeholders) and, in `config/sim.yaml`, `initial_pose_hz: 0.0` are gone; a
  comment keeps that `goal.distance` is measured on the dock. A restated default hid a later
  change of the package default. `test_shipped_overrides_differ_from_the_defaults` fails on an
  entry equal to its package default (for `sim.yaml`, the value after `stack.yaml`); the health
  topics and rules and the simulator's `goal.distance` are kept on purpose.
- The template's bringup keeps only its configuration and two thin launch files:
  `launch/robot.launch.py` and `launch/sim.launch.py` call `robot('robot_bringup')` and
  `sim('robot_bringup')` of `dharma_bringup`, and `robot_bringup/stack.py`, `bringup.py`,
  `launch_utils.py` and their tests are gone, so a product no longer carries a copy of the
  composition that drifts from the stack. The namespace moves to the new `config/bringup.yaml`
  (`init_project.py` writes it there), and the launch gains the arguments of `dharma_bringup`
  (`docking`, `fiducials_detector` now defaults to `aruco`). The new `test/ros/test_composition.py`
  checks against the built stack that the launch files are the thin ones, that every node the
  composition starts or configures is a node of its package (`dharma.console` entry points), that
  the shipped files configure only known nodes, and that `robot.launch.py` takes the robot file or
  names every field it does not set (so a product's measured `robot.yaml` passes it). The product
  guide has a migration section for products made before.
- **Breaking:** a product on the thin launch files gets `dharma_bringup`'s tag detector,
  `fiducials_detector` `aruco` instead of `apriltag_ros`. It detects only the tags a site declares,
  so a site whose `tags.json` lacks `id`, `family` and `size` for a tag loses tag localization and
  docking on that tag. The migration section of the product guide tells products to declare each
  site's tags or to set `fiducials_detector: apriltag` in `config/bringup.yaml`; the Localization
  and Navigation guides name the ArUco detector as the default.
- `docs/guide/Safety.md` follows dharma_control (dharma_navigation #18): in REMOTE a sector
  without fresh data counts as blocked, so with one of several LiDARs dead the robot creeps only
  toward the sectors it sees, and a stale or fully blind scan allows turning in place only.
- The template's `config/robot.yaml` has no value for the fields that must be measured
  (`base_height`, the footprint and the limits): it lists each in a comment marked `# measured`,
  so `robot.launch.py` with the template alone stops and names all eleven, instead of driving a
  real robot with the example robot's body and brakes. `sim.launch.py` without `robot_params:=`
  uses dharma_sim's simulated robot (its `config/robot.yaml`, every field measured), and the
  tmux simulator layout passes that file too. The Robot Profile guide says so, and its brake
  test starts from cautious values written by hand.
- The template's `config/robot.yaml` marks every field that must be measured on the robot
  (`base_height`, the footprint and the limits) with `# measured`, and points the three braking
  values to the brake test (`scripts/brake_test.py`). The Robot Profile guide has a "Required
  fields" section: which fields they are and how to get each.
- The bringup (`robot.launch.py`, `sim.launch.py`) does not launch while the robot file lacks
  one of those fields: the error names every missing one, so a robot nobody measured no longer
  drives with the placeholder body and brakes. An empty robot file now gets this error instead
  of `no robot.* parameters`. A node started without the bringup still takes the package
  default.
- `scripts/setup.sh` is split: `scripts/provision.sh` holds the components of the computer
  (`ros`, `tools`, `livox`, `service`, `timesync`, `ptp`) and reads no checkout, `setup.sh` keeps
  the workspace bootstrap (`repos`, `rosdep`, `build`) and the same commands for every component.
  The dev image installs the Livox SDK with `provision.sh`, so an edit of the workspace bootstrap
  no longer rebuilds the Livox and rosdep layers. `check` takes component names
  (`scripts/setup.sh check build`). `ROS_SETUP` names the ROS setup file sourced before rosdep and
  colcon (default `/opt/ros/$ROS_DISTRO/setup.bash`).
- The repository table exists once, in the guide (`docs/guide/README.md`), with the layer of each
  repository, the hub and `dharma_console`, which the guide's copy lacked; the README links to
  it.
- rosdep no longer skips `python3-loguru` (Dockerfile, CI, `tooling/ci-package.yml`,
  `scripts/setup.sh`): no `package.xml` declares it, so rosdep never looked for it. loguru stays
  an optional import of dharma_utils that these files install by hand.
- The per-package CI (`tooling/ci-package.yml`) skips only `fast_lio` in rosdep, the one vendor
  package that a stack manifest declares (dharma_odometry). `livox_ros_driver2` and `legkilo`
  are gone from the skip list: no package of the stack declares them, and Leg-KILO is dropped.
  Each repository picks the change up with `scripts/sync_tooling.sh`. The CI diagram
  (`docs/diagrams/ci.drawio` and its SVG) and the manual name the same skip key.
- Simulator bringup: `config/sim.yaml` sets `initial_pose_hz: 0` under `sim_robot_node`, so the
  simulator never sends its true pose as the initial pose. The stack localizes from the tag in
  view of the start pose of `mall_loop` (`patrol_start`, added by dharma_sim together with its
  default `initial_pose_hz: 0`), as on the robot; a localization fault no longer hides behind the
  true pose. Needs that dharma_sim release; with an older one, localization stays `NONE` until a
  2D Pose Estimate. `experiments/e2e/drive_route.py` now waits until localization is up from a
  tag, not from any source.
- The stack is checked out by layer: `dharma.repos` puts each repository in
  `src/dharma/<layer>/` (`core`, `estimation`, `perception`, `navigation`, `system`, `tools`)
  instead of eleven folders side by side. Move an existing workspace with
  `scripts/dev.sh import` after removing `src/dharma`, then rebuild.
- VS Code dev containers: one folder per distro (`.devcontainer/foxy/`, `humble/`, `jazzy/`).
  The Humble one moved out of `.devcontainer/devcontainer.json` and Jazzy is new, so VS Code
  asks which distro to open instead of taking Humble. `scripts/init_project.py` renames the
  three.
- Tidy-up: one-line docstrings; the experiment protocols moved to `experiments/README.md`,
  the usage lines of the tools and launch files are comments. No change in behaviour.
- Documentation as plain Markdown in the repository: the GitHub wiki pages moved to `docs/guide/`
  with relative links and the diagram SVGs, so they render on GitHub (also in a private
  repository); the MkDocs site, its Pages workflow and `make -C docs site` are removed.
- The technical manual and the paper are committed as PDFs in `docs/pdf/` (`make -C docs pdf`).
- Python 3.8: `from __future__ import annotations` everywhere, ruff `target-version = "py38"`
  (`tooling/`), no 3.9+ runtime features in the experiments and tools,
  `dharma_utils.math.default_rng` instead of `np.random.default_rng`.
- Experiments: avoidance policies get the robot profile (dharma_navigation main).
- Experiments rerun on dharma_navigation #11 and dharma_perception #12: the follower reads the
  mux state (armed handshake) and the measured twist, avoidance looks around the direction of
  travel; results, tables, figure and the paper's evaluation, abstract and conclusion updated;
  the README's findings table became "Findings and fixes" with before / after numbers.
- Experiments rerun on dharma_navigation #13 (swept-footprint guard, `pass_margin`, rejoin
  planner, corner-aware corridor, reactive defaults): the rig's follower gets the sector centres
  (`ScanInput.centres`) as `path_follower_node` builds it; E1, E3, E4, E5 rerun (E1 and E2
  reproduce their CSVs; E3 changed with the follower's laps); results, tables, figure, README
  findings and open items, and the paper's evaluation, abstract and conclusion updated.
- Docs: Foxy | Humble | Jazzy in the README, guide, manual, paper and CI diagram.

### Removed

- `experiments/e2e/sim_params.yaml`: it pinned the route loader to `/tmp/dharma_sim/sites`, which
  `sim.launch.py` already passes to localization, mapping, navigation and the simulator as one
  `sites_dir` (dharma_bringup #7). `e2e/run.sh` starts the launch without it and takes the
  directory it clears from `dharma_sim.utils.files.SITES_DIR` instead of restating it.
- The tmux layouts: `scripts/start_tmux.sh`, `scripts/tmux/` and their test. They started each
  package by hand and had drifted from the bringup (a driver form it rejects, the stack file not
  merged, perception and health without the stack file); `robot.launch.py` and `sim.launch.py`
  start the same stack. `init_project.py` no longer edits them. The dev container keeps tmux and
  its `tmux.conf`.

### Fixed

- The boot service starts with the launch defaults: the environment template of
  `scripts/provision.sh` (`/etc/<service>/robot.env`) no longer writes `ROBOT_NS=robot`,
  `ODOMETRY=fast_lio` and `SITES_DIR=$HOME/sites`, only commented examples. A set variable wins
  over the launch default, so the service ignored the product's namespace in
  `config/bringup.yaml` and kept its maps in `~/sites` while a hand launch used `~/dharma/map`.
  `scripts/setup.sh check service` warns when an existing file still sets one of them (no
  automatic edit of `/etc`). `init_project.py` writes the namespace into `config/bringup.yaml`
  only.
- `scripts/start_tmux.sh robot` keeps the camera throttle and the tag detector:
  `scripts/tmux/robot.yaml` starts perception with `fiducials:=true` instead of relying on
  `perception.launch.py`'s default, which dharma_perception #6 turns off. A test checks that
  every tmux layout that starts perception passes `fiducials`.
- The `experiments` job is green against the stack's `main` again. The rig builds the
  perception `Frame` by keyword (the ring field is gone), and the follower driver fills an empty
  `controller` from `robot.kinematics` as `path_follower_node` does. The dead-code check no longer
  allows the tag and `SITES_DIR` names that have callers now, lists `io.read_tags` (no caller
  since localization reads `read_site_tags`) for removal, and the bringup takes its list of
  measured fields from `dharma_utils.robot.MEASURED` instead of a copy.
- `scripts/setup.sh check` asks for a rebuild after any checkout moved: the build stamp records the
  commit of the hub and of every repository of `dharma.repos` and `external.repos`, not the hub's
  commit only, and `check` names the checkouts that changed.
- `scripts/sync_tooling.sh` without arguments finds the checkouts under `src/dharma/<layer>/`
  again; it searched one level too shallow and found no repository since the layered layout.
- Jazzy: FAST_LIO builds on a fresh clone. `external.repos` takes the DarmawanRobotics fork
  (upstream `ROS2` with C++17 from ROS 2 Iron on; Foxy and Humble keep C++14) at a pinned
  commit, and `scripts/dev.sh import` without vcstool accepts a commit as the version.
- Bringup: package launches see only their explicit arguments on Foxy too (no
  `GroupAction(forwarding=False)` there: the scope unsets the bringup's arguments).
- `test_init_project` registers the module before running it (dataclasses with postponed
  annotations).
- macOS dev container: `scripts/dev.sh build` and `test` failed on the bash 3.2 of macOS in an
  interactive terminal (an empty array under `set -u`); `dev.sh` imports the stack with plain
  git when vcstool is missing; the image builds with a host gid that the image already has
  (macOS gid 20, `dialout` in Ubuntu) and on Linux the container user gets the caller's uid /
  gid by default.
- `scripts/dev.sh test` tests the stack and the bringup and leaves out the third-party code of
  `src/external`: the lint failures of `livox_ros_driver2` made it red on a clean workspace.
  It deletes older result files first, so the result is that of the run. `--base-paths src`
  tests everything.
- `scripts/init_project.py`: a product with the names of the guide (`my_robot_bringup`) passes
  its first lint run. The rename pushed one docstring of `experiments/common/worlds.py` over the
  line limit (ruff `E501`), which `pre-commit` does not rewrite. The guide says what to do when a
  longer name does the same.
- A product can measure its braking limits: `brake_test.py` moved from `docs/manual/tools/` to
  `scripts/brake_test.py`. `scripts/init_project.py` deleted it with `docs/manual`, although
  `max_decel`, `max_yaw_accel` and `reaction_time` of the robot profile are measured with it.
  It is executable, its analysis has tests, and the README of a new product points to the
  procedure (guide, Robot Profile).
- `scripts/brake_test.py drive` no longer moves the robot without odometry. Before, it sent the
  test speed at once: with a wrong `--odom` topic the robot drove at speed and the CSV held no
  measurement, and Ctrl-C left without a zero command. Now it waits up to 2 s for the first
  Odometry and exits with an error without moving, stops with zeros when the Odometry goes stale
  for 0.25 s, and sends a zero, writes the CSV and shuts down on every way out, Ctrl-C included
  (rclpy no longer shuts the context down on Ctrl-C first).

## [0.2.0] - 2026-10-23

The hub of the stack and the template a robot product is generated from.

### Added

- `dharma.repos` (every Dharma repository) and `external.repos` (livox_ros_driver2, FAST-LIO,
  optional Leg-KILO).
- Dev containers for Humble and Jazzy (`docker/`, `compose.yaml`, `.devcontainer/`): XFCE over
  VNC / noVNC on localhost, Livox-SDK2, the rosdep keys of every package, pre-commit and ruff;
  separate build/install/log volumes per distro.
- `scripts/dev.sh` (up, shell, build, test, vnc, down, clean, import; `--distro`),
  `scripts/setup.sh` (check / install ros, tools, repos, livox, rosdep, build, service),
  `scripts/start_tmux.sh` (one window per subsystem from `scripts/tmux/*.yaml`),
  `scripts/init_project.py` (template -> product), `scripts/sync_tooling.sh`.
- `tooling/`: the canonical ruff, clang-format, editorconfig, prettier, pre-commit and
  per-repository CI files.
- `robot_bringup` placeholder package: the robot profile (`config/robot.yaml`), stack overrides
  (`config/stack.yaml`, `config/sim.yaml`), `robot.launch.py` (the whole stack, optional robot
  driver) and `sim.launch.py` (the same stack on dharma_sim
  ; the composition in one module
  (`stack.py`), every include in its own launch scope; the robot profile validated at launch;
  the started nodes handed to the health monitor.
- CI: pre-commit lint, script tests, the whole stack built on Humble and Jazzy with same-branch
  dependencies, robot_bringup tests.
- README, CONTRIBUTING, pull request template, docs index.
