<div align="center">

# Dharma

**A robot-agnostic ROS 2 autonomy stack for legged and wheeled service robots: LiDAR-inertial
odometry, fiducial localization, occupancy mapping with sites, path finding and following, a
safety mux with a protective field, health monitoring and a simulator. This repository is the
hub of the stack; a robot runs it as released, with one config folder of its own.**

[![CI](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml)
[![Docs](https://img.shields.io/badge/docs-guide%20%C2%B7%20manual%20%C2%B7%20paper-4a6a9a)](docs/README.md)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Docker](https://img.shields.io/badge/dev-Docker%20%2B%20VNC-2496ED?logo=docker&logoColor=white)](compose.yaml)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Docs site](https://darmawanrobotics.github.io/Dharma/) · [Repositories](#repositories) · [Architecture](#architecture) · [Quick start](#quick-start) ·
[Bringup](#bringup) · [Scripts](#scripts) · [CI](#ci) · [Guide](docs/guide/README.md) · [Manual (PDF)](docs/pdf/dharma_manual.pdf) · [Paper (PDF)](docs/pdf/dharma_paper.pdf)

</div>

---

Dharma knows nothing about a particular robot: geometry, limits and frames come from one robot
profile (`robot.*` parameters) that the bringup passes to every node, and the robot driver is a
package in its own workspace that meets the [driver contract](docs/guide/Driver-Contract.md). A robot (a tour guide, an inspection robot, ...) runs the
stack as released, built from a release tag of this repository, with one config folder
(`robot.yaml`, `bringup.yaml`, `stack.yaml`, `sim.yaml`, `sites/`) that one launch takes. The
config folders live in the private repository
[dharma_robots](https://github.com/DarmawanRobotics/dharma_robots), one per robot:
[New Robot](docs/guide/New-Robot.md).

## Repositories

The stack lives in this repository, one folder per part under
`src/dharma/<layer>/<package>`; [external.repos](external.repos) adds the Livox driver and
FAST-LIO (opt-in, `scripts/dev.sh import`). What each package holds is in the
[guide's package table](docs/guide/README.md#repositories). Each part was once its own
repository; those are archived, their history is in this one.

## Architecture

```
            ┌──────────────────────────────────────────────────────────────┐   ┌────────────────┐
 app        │ application: the robot's features (tours, inspection, ...)   │   │ safety         │
            ├──────────────────────────────────────────────────────────────┤   │                │
 navigation │ planner · route loader · path follower · obstacle avoidance  │   │ control mux:   │
            ├──────────────────────────────────────────────────────────────┤   │ the only       │
 world      │ occupancy grid · sites (map, fiducials, routes)              │   │ cmd_vel, e-stop│
            ├──────────────────────────────────────────────────────────────┤   │ protective     │
 estimation │ LiDAR-inertial odometry · localization (EKF) · sector scans  │   │ field          │
            ├──────────────────────────────────────────────────────────────┤   │ health monitor │
 robot      │ the robot driver (vendor package) or dharma_sim              │   │ speed scale    │
            └──────────────────────────────────────────────────────────────┘   └────────────────┘
 base         dharma_utils (robot profile, config, math, DharmaNode) · dharma_interfaces
```

- **Every node** subclasses `DharmaNode`: typed parameters validated on start and on every
  `ros2 param set`, the shared robot profile, structured logs, guarded timers.
- **Safety on the side**: navigation publishes `control/nav_cmd_vel`; the control mux arbitrates
  it against operator sources, applies the protective field on the 360° safety scan and the
  health speed scale, and is the only publisher of the driver's `cmd_vel`.
- **Frames** from `robot.frames` (`map -> odom -> base_link`); relative topic names; the robot
  profile namespaces the driver (`/<ns>/cmd_vel`, `/<ns>/odom`).

## Quick start

**A new robot**: a config folder from the example, checked, then the stack on the simulator
([New Robot](docs/guide/New-Robot.md)):

```bash
scripts/new_robot.py my_robot --namespace my_robot --out ../dharma_robots
scripts/check_robot.py ../dharma_robots/my_robot            # no problems; --strict: ready to launch
ros2 launch dharma_bringup sim.launch.py config:=../dharma_robots/my_robot rviz:=true
```

**Dev container** (Linux / macOS, no local ROS needed):

```bash
scripts/dev.sh doctor              # Docker, memory, architecture, import tool (macOS: start here)
scripts/dev.sh up                  # builds the image, starts it
scripts/dev.sh build               # colcon build (humble; --distro foxy|jazzy for the others)
scripts/dev.sh test
scripts/dev.sh shell               # then: ros2 launch dharma_bringup sim.launch.py config:=robots/example rviz:=true
scripts/dev.sh vnc                 # the desktop: vnc://localhost:5901 or noVNC on :6080
```

Foxy, Humble and Jazzy run side by side (`--distro foxy`: ports 5903 / 6082, `--distro jazzy`:
5902 / 6081), each with its own build, install and log volumes. VS Code: _Reopen in Container_
and pick the distro (`.devcontainer/foxy/`, `humble/`, `jazzy/`). **macOS** (Apple Silicon or Intel): Docker Desktop,
OrbStack or colima with at least 8 GB of memory; the images build natively for arm64, vcstool
is optional (only `scripts/dev.sh import` of external.repos uses it) and `dev.sh` runs on the
bash 3.2 of macOS; see
[Getting Started](docs/guide/Getting-Started.md#1-get-the-workspace).

**Natively** (Ubuntu 20.04 + Foxy, 22.04 + Humble or 24.04 + Jazzy, also the robot computer):

```bash
scripts/setup.sh check                        # what is there, what is missing
scripts/setup.sh install                      # tools, rosdep, build
scripts/setup.sh install livox external build # opt-in: Livox-SDK2, external.repos (FAST-LIO)
scripts/setup.sh install fast_lio build       # opt-in: FAST-LIO for a LiDAR that is not a Livox
scripts/setup.sh install timesync ptp         # robot computer: one clock (chrony, LiDAR PTP)
ros2 launch dharma_bringup sim.launch.py config:=robots/example  # the stack on the simulator
```

## Bringup

[dharma_bringup](src/dharma/system/dharma_bringup) holds the composition of the stack and two
launch files that take a robot config folder (`config:=<folder>`, default
`DHARMA_ROBOT_CONFIG`):

| Launch                                     |                                                                                                                      |
| ------------------------------------------ | -------------------------------------------------------------------------------------------------------------------- |
| `dharma_bringup robot.launch.py config:=…` | odometry, localization, perception, mapping, navigation, control, health; driver with `robot_driver:=<pkg>[/<file>]` |
| `dharma_bringup sim.launch.py config:=…`   | the same stack on dharma_sim (odometry external), `rviz:=true` for RViz                                              |

[robots/example](robots/example) is the example folder:

| File           |                                                                                  |
| -------------- | -------------------------------------------------------------------------------- |
| `robot.yaml`   | the robot profile (`/**: ros__parameters: robot: ...`), validated at launch      |
| `bringup.yaml` | the robot's defaults of the launch arguments, for example `fiducials_detector`   |
| `stack.yaml`   | per-node overrides of the package defaults for this robot                        |
| `sim.yaml`     | the robot's changes on the simulator, over dharma_sim's `config/stack.yaml`      |
| `sites/`       | the robot's sites (maps, tags, routes); the sites directory of `robot.launch.py` |

Details in the [package README](src/dharma/system/dharma_bringup/README.md).

## Scripts

| Script                    |                                                                                                                                                                                                                                                    |
| ------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `scripts/dev.sh`          | dev container: `up`, `shell`, `build`, `test`, `exec`, `vnc`, `down`, `clean`, `import`, `doctor`; `--distro foxy\|humble\|jazzy`                                                                                                                  |
| `scripts/check.sh`        | before a push: the CI checks on what changed against `main` (`--base REF`, `--all`): pre-commit, `scripts/test`, colcon build and test of the changed packages and their dependents in the dev container (`--distro`, `--domain-id`, `--no-build`) |
| `scripts/setup.sh`        | robot / dev machine: `check [component]`, `install ros tools livox external fast_lio rosdep build service` (`livox`, `external`, `fast_lio` opt-in); the build stamp holds every checkout's commit                                                 |
| `scripts/provision.sh`    | the computer only (no workspace): `check`, `install ros tools livox service timesync ptp`; `setup.sh` uses it, the dev image runs it                                                                                                               |
| `scripts/brake_test.py`   | commissioning: measure the braking limits of the robot profile (`drive` on the robot, `analyze`, `demo`), see [Robot Profile](docs/guide/Robot-Profile.md#measure-the-braking-limits)                                                              |
| `scripts/check_robot.py`  | check a robot config folder (the launch's check with the stack sourced, else structural): exit 0 no problems, 1 with the reasons; `--strict`: pending fields too                                                                                   |
| `scripts/check_driver.py` | on the running robot: check the driver against the [driver contract](docs/guide/Driver-Contract.md) (`--namespace NS [--timeout S] [--no-motion-check]`): topics, rates, diagnostics, services, `cmd_timeout` with one zero Twist; exit 0 or 1     |
| `scripts/new_robot.py`    | a new robot config folder from `robots/example`: `new_robot.py <name> --namespace <ns> [--out DIR]`                                                                                                                                                |
| `scripts/release.py`      | a release: `X.Y.Z [--date] [--dry-run] [--allow-empty NAME ...]` sets the version in every stack package, CHANGELOG and the docs; commits and tags nothing (prints the git commands)                                                               |

## CI

[ci.yml](.github/workflows/ci.yml) runs on every pull request and on `main`:

| Job           |                                                                                                                                                                                    |
| ------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `lint`        | the pre-commit hooks on every file                                                                                                                                                 |
| `scripts`     | shell syntax, the tests in `scripts/test`, the compose file                                                                                                                        |
| `experiments` | the experiment smoke tests on the stack in `src/dharma`                                                                                                                            |
| `build-test`  | on Foxy, Humble and Jazzy: every package of the stack built and tested                                                                                                             |
| `dev-image`   | the Jazzy dev image built from `docker/Dockerfile`, then `scripts/dev.sh import`, `up`, `build` and `test` in it: the stack and `external.repos` built, the tests of the stack run |

`dev-image` is the dev container of the [quick start](#quick-start) on a clean checkout: a
Dockerfile that does not build or third-party code that does not compile (FAST_LIO) turns it red.
Its test step is non-blocking: some timed ROS tests of the stack still fail under the load of a
CI runner, so a failing stack test shows as a failed step with an annotation in a green job. Only
Jazzy is built there. A run takes about 11 to 15 minutes; the image layers are kept in the GitHub
Actions cache ([compose.ci.yaml](.github/compose.ci.yaml)), so a run rebuilds only the layers
that changed.

The stack is in this repository, so CI needs no secret. The robot config folders are checked by
the CI of dharma_robots with `scripts/check_robot.py` (structural there: no ROS, so no
`bringup.yaml` or node-section checks).

## Docs

- **[Guide](docs/guide/README.md)**: getting started, architecture, safety, every subsystem,
  operation and development (Markdown, renders on GitHub).
- **[Technical manual (PDF)](docs/pdf/dharma_manual.pdf)** and **[paper (PDF)](docs/pdf/dharma_paper.pdf)**;
  their LaTeX sources and the diagrams are in [docs/](docs/README.md) (`make -C docs pdf`).
  Conventions for code, commits and releases: [CONTRIBUTING.md](CONTRIBUTING.md); changes:
  [CHANGELOG.md](CHANGELOG.md).

Dharma is released under the [Apache License 2.0](LICENSE). The optional NeuPAN controller
([dharma_neupan](src/dharma/navigation/dharma_neupan/README.md#license)) runs NeuPAN, which is
GPL-3.0, not part of this repository and installed separately with pip; a robot image that ships
NeuPAN together with Dharma is a combined work under the terms of the GPL-3.0. Dharma's source
stays Apache-2.0.
