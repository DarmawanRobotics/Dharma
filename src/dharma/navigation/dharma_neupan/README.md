<div align="center">

# dharma_neupan

**NeuPAN as a path controller of the Dharma path follower: an omni robot drives its route
around the raw LiDAR points with a neural proximal MPC, first the DEEP Robotics Lynx S10 Pro.**

[![CI](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/Dharma/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Controller](#controller) · [Install](#install) · [Parameters](#parameters) ·
[DUNE model](#dune-model) · [Tests](#tests) · [Build](#build) · [License](#license)

</div>

---

NeuPAN (Han et al., T-RO 2025) solves a model predictive control problem with one collision
constraint per obstacle point; a small network (DUNE) trained for the robot's body gives the
distances. This package makes it the path controller `neupan` of `path_follower_node`
([dharma_navigation](../dharma_navigation)): it registers `neupan` in the entry point group
`dharma.controllers`, so dharma_navigation never imports it. It drives omni robots only
(`robot.kinematics: omni`: vx, vy, wz).

NeuPAN, PyTorch and cvxpy are **optional** and not dependencies of the package (rosdep and apt
do not install them, CI does not have them): a robot that wants `neupan` installs them with pip
([Install](#install)). Without them the package still builds and loads, `neupan` is not offered
(`navigation/controller`, the bridge's `controllers`) and `controller: neupan` is refused with
the reason.

## Controller

Every control tick the follower hands the controller the route, the pose, the speed it allows
and the safety scan's points (robot frame, the points of unseen directions included). The
controller

- keeps the points within `range_m` (5 m) of the body, drops the ones inside it, one per
  `voxel_m` cell, the nearest first;
- picks a lane: the route itself, or the free lane beside it nearest the robot
  (`max_lane_offset`, `lane_margin`, `lane_lookahead`), and gives NeuPAN that line as its initial
  path;
- solves NeuPAN (DUNE + NRMP) at most every `solve_period` (0.1 s): NeuPAN's omni model plans
  map-frame poses `step_time` (0.1 s) apart;
- drives along that plan, between solves too: the plan's velocity at that moment plus
  `plan_gain` (1/s) per metre the robot is off the planned position, so a slow solve (0.2 s
  apart on the S10) no longer leaves it on the first step's velocity, drifting off the plan. It
  turns this into the body frame; wz turns the body along the route;
- never backs off along the route (`max_reverse_speed` 0), caps the speed **along the route**
  to the follower's (0 when the follower holds; a faster plan is scaled: the same path, slower)
  and the part **across** it on its own to the robot's `max_vy`, the part along kept; then vx,
  vy to the robot. NeuPAN's omni model has one speed limit in every direction
  (`hypot(max_vx, max_vy)`), so it plans swerves faster than the robot strafes, and scaling the
  whole velocity into the limits cut the forward part with the swerve. On the S10 (`max_vy`
  0.4) a plan of 0.62 m/s along and 0.66 m/s across at 0.8 m/s cruise drove 0.38 and 0.40, now
  0.62 and 0.40; at 0.4 m/s, 0.23 and 0.50 drove 0.17 and 0.36, now 0.23 and 0.40. The robot
  then swerves flatter than planned: the next solve starts from where it is, and the guard and
  the field check the command;
- keeps its clock running while the follower does not drive it (a pause, REMOTE, a hold: the
  `idle` hook), so after a gap longer than `solve_period` it solves anew instead of driving the
  plan from before the gap toward where the robot was then;
- holds (0, 0) and reports `ok: false` when NeuPAN fails, returns values that are not finite,
  stops itself (closer than `collision_threshold`) or solves slower than `max_solve_ms`.

It uses the follower's controller hooks: `planned` (NeuPAN's states in the map frame, on
`navigation/controller_plan` and the bridge's controller plan stream), `status`
`{solve_ms, min_distance, ok, lane}` (in `navigation/controller`, the bridge state's `neupan`;
`lane`: m, +left of the route), `lane` and `idle`. The follower counts off path and progress
from the lane once the robot comes near it (at most `path_shift.max_lead`, 0.25 m, ahead of the
robot, as path shift's offset), so passing an obstacle 0.6 m or more beside the route does not
slow it to `speed.min_speed` (and beyond 1.5 m stop it as off path), nor does the swerve onto
the lane or back, and a lane beside a corner does not make the progress skip it. The protective
field of `control_mux_node` and the follower's guard check its commands as any other
controller's.

With `own_avoidance: true` (default) the follower's avoidance mode (path shift) does not run
while NeuPAN drives; `false` keeps it, and NeuPAN follows the shifted route.

Switch at run time from the app with the bridge command `set_controller {"name": "neupan"}`
(refused while a route runs), back with `holonomic`; or start with it (`controller: neupan`).

## Install

NeuPAN needs Python 3.10+, PyTorch, cvxpy and cvxpylayers. On the S10 (Ubuntu 24.04, Python
3.12.3, Jazzy) they are installed natively for the user that runs Dharma, with pip, the apt numpy
kept (numpy pinned to the apt version: 1.26.4 on Ubuntu 24.04):

```bash
python3 -c 'import numpy; print("numpy==" + numpy.__version__)' > ~/neupan-constraints.txt
pip install --user --break-system-packages -c ~/neupan-constraints.txt \
  torch==2.15.0 --index-url https://download.pytorch.org/whl/cpu      # CPU, aarch64 wheel
pip install --user --break-system-packages -c ~/neupan-constraints.txt \
  cvxpy==1.7.5 cvxpylayers==1.0.4 ecos==2.0.14 scipy==1.17.1 gctl==1.2 dill colorama rich
git clone https://github.com/LihanChen2004/NeuPAN ~/src/NeuPAN && git -C ~/src/NeuPAN checkout 145ed48
cd ~/src/NeuPAN && pip install --user --break-system-packages --no-deps -e .
python3 -c 'import neupan, torch, cvxpy, cvxpylayers; print("ok")'
```

The NeuPAN install **must be editable** (`-e`): its `pyproject.toml` has
`py-modules = ['neupan']`, so a normal wheel holds only the dist-info and `import neupan` fails.

Versions tested (PC x86_64 and S10 aarch64): torch 2.15.0+cpu, cvxpy 1.7.5, cvxpylayers 1.0.4,
ecos 2.0.14, diffcp 1.1.8, scipy 1.17.1, numpy 1.26.4, gctl 1.2. Restart the stack afterwards:
the follower checks for the libraries when it starts.

## Parameters

Parameters of `path_follower_node`, prefix `neupan.`, all in the manual's parameter reference
(and `dharma_neupan/config.py`, `NeuPANConfig`); a change rebuilds the controller (about a
second). The S10 lines in its robot config folder (dharma_robots `s10/stack.yaml`):

```yaml
/**/path_follower_node:
  ros__parameters:
    # controller: neupan # or switch to it from the app (set_controller)
    neupan.dune_checkpoint: "" # empty: the packaged S10 model (0.84 x 0.46 m, centred)
    neupan.d_max: 0.25 # m, clearance it aims for
    neupan.d_min: 0.05 # m, clearance it keeps at least (the mux field still guards)
    neupan.eta: 1.0
    neupan.max_solve_ms: 250.0 # a slower solve holds the robot (status ok false)
    neupan.threads: 2 # torch threads: keep off the cores isolated for the driver
```

The DUNE model fits one body: `dune_checkpoint` must be trained for `robot.footprint`. The
`.json` next to the model is checked: front, rear and half_width within 1 cm, else the controller
is refused.

## DUNE model

`models/s10_dune.pth` (installed to `share/dharma_neupan/models`, found there or in the source
tree), footprint 0.84 x 0.46 m centred (front = rear = 0.42, half_width 0.23), trained on a PC
CPU (x86_64, 12 threads) with NeuPAN's own training:

```bash
cd src/dharma/navigation/dharma_neupan
OMP_NUM_THREADS=12 python3 tools/train_dune.py tools/s10_dune_train.yaml
# data_size 100000, range [-6, -6, 6, 6] m, batch_size 128, epoch 1000, lr 1e-4 halved every 400
```

NeuPAN writes the checkpoints to `tools/model/<model_name>/` (ignored by git). Copy the chosen
one to `models/<name>.pth` with a `<name>.json` naming its body (front, rear, half_width), as
`models/s10_dune.json` does.

The first run (batch 256, 1500 epochs) segfaulted after epoch 300 (17 min); the retry with batch
128 stopped at about epoch 520 after 6.4 min with a torch DataLoader error (a corrupted batch
tensor). Both look like faults of torch 2.15 on that PC, not of the data. The packaged model is
the retry's epoch 500 checkpoint: validation distance loss 9.1e-7, mu loss 1.5e-5 (the losses
had flattened by then). Train again with the same command when torch behaves.

## Tests

`test/unit`: the geometry and the controller around a stand-in for NeuPAN (no NeuPAN needed,
run everywhere), and `test_offline.py`, NeuPAN itself on a kinematic S10 at 10 Hz (skipped
without NeuPAN, PyTorch or cvxpy); `test/test_style.py`. The offline cases: a straight 8 m route
in a 1.2 m corridor, the 360-sector safety scan, 0.4 m/s:

- a box from the right wall to 0.2 m right of the route (0.8 m gap): passes and reaches the end,
  min clearance 0.10 m;
- a box from the right wall to the route (0.6 m gap, 7 cm a side): stops before the box without
  contact (xfail);
- the corridor blocked: holds 0.22 m before the box without pushing, min clearance 0.23 m.

Solve time (PC, 2 torch threads): mean 9-11 ms, p95 14 ms, max 66-83 ms (the first solves). On
the RK3588 expect about 3x: mean about 30 ms, p95 about 45 ms.

```bash
colcon test --packages-select dharma_neupan && colcon test-result --verbose
python3 -m pytest -s test/unit/test_offline.py   # with NeuPAN; DHARMA_NEUPAN_DUNE=<model.pth> tests another model
```

## Build

Needs [`dharma_navigation`](../dharma_navigation) and [`dharma_utils`](../../core/dharma_utils),
in the same workspace; NeuPAN only to drive with it ([Install](#install)).

```bash
cd Dharma                          # the hub workspace: the stack is in src/dharma
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to dharma_neupan
colcon test --packages-select dharma_neupan && colcon test-result --verbose
```

## License

dharma_neupan is released under the [Apache License 2.0](LICENSE), as the rest of Dharma: its
code was written for Dharma, and no NeuPAN code is copied into it. NeuPAN is licensed under the
GPL-3.0 and is not part of this repository: it is an optional run-time dependency that a robot
installs with pip ([Install](#install)), imported only when the controller is built.

- Dharma's source, this package included, stays Apache-2.0.
- A robot image (or any other distribution) that ships NeuPAN together with Dharma is a combined
  work under the terms of the GPL-3.0: whoever distributes it does so under the GPL-3.0 for the
  whole (Apache-2.0 code may be combined with GPL-3.0 code), e.g. with the corresponding source.
- Without NeuPAN installed a robot carries no GPL code, and `neupan` is not offered.

## Attribution

- NeuPAN: R. Han et al., "NeuPAN: Direct Point Robot Navigation with End-to-End Model-based
  Learning", IEEE Transactions on Robotics, 2025, https://github.com/hanruihua/NeuPAN, GPL-3.0;
  used through the fork https://github.com/LihanChen2004/NeuPAN (commit 145ed48).
- nav2_neupan_controller (Apache-2.0): the idea of feeding NeuPAN a ROS path and scan from a
  controller plugin. Its omni command passes NeuPAN's map-frame velocity as the body velocity;
  this package turns it into the body frame.

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one folder per part in the hub:
[utils](../../core/dharma_utils) ·
[interfaces](../../core/dharma_interfaces) ·
[odometry](../../estimation/dharma_odometry) ·
[localization](../../estimation/dharma_localization) ·
[perception](../../perception/dharma_perception) ·
[mapping](../../estimation/dharma_mapping) ·
[navigation](../dharma_navigation) ·
[control](../dharma_control) ·
**neupan** ·
[health](../../system/dharma_health) ·
[console](../../system/dharma_console) ·
[bringup](../../system/dharma_bringup) ·
[bridge](../../system/dharma_bridge) ·
[rviz](../../tools/dharma_rviz) ·
[sim](../../tools/dharma_sim).

A robot runs a Dharma release (a checkout of a hub tag) with its own config folder
and passes its robot and site values in its own parameter files, on top of the package defaults.
Releases follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_neupan is released under the [Apache License 2.0](LICENSE); NeuPAN, installed
separately, under the GPL-3.0 ([License](#license)).
