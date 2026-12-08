# Contributing

The conventions of this repository (the stack packages in `src/dharma`, the example robot config
folder in `robots/example`, the scripts and the docs). The design behind them is in the [manual](docs/README.md).

## Code

| Rule          |                                                                                                                                                                                                                               |
| ------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Layout        | `<pkg>/core/` pure Python + numpy (no rclpy, messages, tf2, launch), `<pkg>/utils/` ROS-side helpers, thin `*_node.py` nodes; `config/<pkg>.yaml`, `launch/<pkg>.launch.py`, `test/unit`, `test/ros`, `test/test_style.py`    |
| Size          | modules <= 300 lines, tests <= 400; ruff's complexity limits (12) are on: split, do not `noqa`                                                                                                                                |
| Families      | an abstract base in `base.py`, one implementation per file, a `dharma_utils.plugins.Registry` (open to entry points, so an outside package adds one without forking)                                                          |
| Nodes         | subclass `dharma_utils.ros.DharmaNode`, start with `run(MyNode)`; `declare_config` / `declare_robot`, `self.log`, `self.tf`, `every()`                                                                                        |
| Robot         | nothing robot-specific in code: geometry, limits and frames come from the `robot.*` profile (`dharma_utils.robot.RobotProfile`)                                                                                               |
| Parameters    | dataclasses with `param(default, doc=, unit=, min=, max=)`, validated on start and on every `ros2 param set`; safety limits `live=False`; units in names (`_sec`, `_m`), radians inside                                       |
| Style         | English, one-line docstrings on public API, type hints, frozen dataclasses, `Enum` states, no `print`, no bare `except`, no commented-out code                                                                                |
| Compatibility | ROS 2 Foxy, Humble and Jazzy, Python 3.8+ (`from __future__ import annotations`, no 3.9+ runtime features), numpy >= 1.17; distro differences only through `dharma_utils.ros`                                                 |
| Interfaces    | relative topic names, typed latched status messages, separate `Trigger` services for safety actions (never a SetBool "true = on")                                                                                             |
| Launch        | `params_file`, `robot_params`, `use_sim_time`, `log_level`; parameters `[defaults, robot_params?, params_file?, {non-empty overrides}]`; no launch file includes another package's launch file (dharma_bringup composes them) |
| Tests         | every fixed defect gets a regression test; ROS tests use unique node names and `rclpy.init()` / `try_shutdown()` per test; never name a module-level helper `setup` / `teardown`                                              |

Lint and format run through pre-commit, locally and in CI:

```bash
pip install pre-commit && pre-commit install
pre-commit run --all-files          # ruff, clang-format, prettier, shellcheck, yaml/xml checks
```

## Before you push

CI runs the same checks as `scripts/check.sh`, so run it before every push: a docstring that a
package's `test_style.py` rejects or a Markdown table that prettier reformats then fails here,
not in CI.

```bash
pip install pre-commit && pre-commit install   # once: the hooks run on every commit
scripts/dev.sh up                              # once per session: the dev container
scripts/check.sh                               # what changed against main
scripts/check.sh --all                         # every file and every package (slow)
scripts/check.sh --distro jazzy --domain-id 34 # another container, a ROS domain of its own
```

It runs pre-commit on the changed files, `scripts/test` when `scripts/` changed, and in the dev
container `colcon build` and `colcon test` of the changed packages and of every package that
depends on them (a change of `ruff.toml` counts for every package). `--base REF` compares with
another ref, `--no-build` skips the container.

## Build and test

```bash
scripts/dev.sh up && scripts/dev.sh build && scripts/dev.sh test   # dev container, humble
scripts/dev.sh --distro jazzy up                                   # the same on jazzy (or foxy)
colcon build && colcon test && colcon test-result --verbose         # natively
```

`ament_python` packages declare `extras_require={'test': ['pytest']}`, otherwise colcon runs no
tests; check that `colcon test-result` reports your tests, not 0.

## Documentation

The manual's parameter and interface tables (`docs/manual/generated`), the diagram exports
(`docs/diagrams/pdf`, `docs/diagrams/svg`) and the manual and paper PDFs (`docs/pdf`) are built
locally and committed: GitHub, the guide and the documentation site show them without a build. CI
fails when one is stale, so rebuild them in the pull request that changes their sources:

```bash
make -C docs reference              # tables from the code (a change of a config dataclass or a .msg)
make -C docs diagrams               # after a .drawio change; DRAWIO_DOCKER=1 without draw.io
make -C docs pdf                    # manual and paper (LaTeX with latexmk and IEEEtran)
make -C docs check                  # what CI checks
```

`reference` runs in the dev container too (`scripts/dev.sh exec make -C docs reference`); it
finds the packages by their `package.xml` under `src/`. The CI job `docs-check` runs
`reference.py --check` (the tables must equal what the code generates) and
`scripts/docs_fresh.py`: the last commit that changed an export must contain the last commit
that changed any of its sources (a `.drawio` for its exports; the chapters, the generated tables,
`authors.tex`, `macros.tex`, the bibliography and the diagram PDFs for the two documents). Bytes
are not compared: draw.io and LaTeX write dates into every PDF. The job `docs-pdf` builds both
documents with LaTeX, fails on an error or an undefined reference, and uploads them as the
artifact `docs-pdf`.

## Commits, branches and pull requests

- [Conventional Commits](https://www.conventionalcommits.org), one short line:
  `fix(mux): rotation inside the field`, `refactor(follower): split the state machine`,
  `feat(bringup)!: ...` for a breaking change.
- Branches `fix/<topic>`, `feat/<topic>`, `refactor/<topic>`, `docs/<topic>`, `ci/<topic>`; one
  topic per pull request into `main`. CI must be green on Foxy, Humble and Jazzy.
- A change across several packages is one branch and one pull request: CI builds and tests every
  package together.
- Safety-relevant changes (speeds, limits, e-stop, avoidance, the control mux, the robot
  profile) need a test that drives the logic, a note on how it was tried on the robot (slow,
  open area, someone at the e-stop) and a CHANGELOG entry.

## Releases

Dharma follows [SemVer](https://semver.org) with a [Keep a
Changelog](https://keepachangelog.com) `CHANGELOG.md` in the root and in every package. The stack
has one version: a release sets it in every package and is one tag `vx.y.z` of this repository on
`main`. `scripts/release.py` writes it in one go:

```bash
git switch -c release/x.y.z
scripts/release.py x.y.z --dry-run   # what it would change
scripts/release.py x.y.z             # --date YYYY-MM-DD, default today
make -C docs diagrams pdf           # the version is in the repository diagram and the PDFs
git commit -am "chore(release): x.y.z"
# pull request into main; once merged, on main:
git tag vx.y.z && git push origin vx.y.z
```

It sets `<version>` of every `package.xml` in `src/dharma`, `version=` of their `setup.py`,
`__version__` of their modules, `\DharmaVersion` in `docs/authors.tex` and the version named in
the guide, the manual and the repository diagram. It moves `## [Unreleased]` of the root
CHANGELOG and of every package CHANGELOG to `## [x.y.z] - date` under a new empty
`## [Unreleased]`. It refuses a version that is not greater than the current one and a
CHANGELOG with nothing under `[Unreleased]`; `--allow-empty dharma_rviz hub` releases those
(folder name of the package, `hub` for the root) with a "no change" line. It commits and tags
nothing; it prints the git commands.

A robot moves to a release by checking out its tag in the Dharma workspace and building it again
([New Robot](docs/guide/New-Robot.md#3-the-dharma-workspace)); its config folder in dharma_robots
has no version of the stack.

The stack packages were separate repositories before; those are archived. Their old tags are kept
here as `dharma_<repo>/vx.y.z`, their unmerged branches as `archive/dharma_<repo>/<branch>`.

## Maintainers: tooling

One lint configuration (`.pre-commit-config.yaml`, `ruff.toml`, `.prettierrc.yaml`,
`.clang-format`, `.editorconfig`) and one CI (`.github/workflows/ci.yml`) in the root cover every
package; packages carry no copies.
