# Changelog

All notable changes to dharma_bringup. Format: [Keep a Changelog](https://keepachangelog.com),
versions follow [SemVer](https://semver.org).

## [Unreleased]

### Added

- The package: an empty ament_python package with the shared tooling of the stack.
- The composition of the stack, moved from the Dharma template's `robot_bringup`: `stack.py`,
  `bringup.py` and `launch_utils.py` with their tests. `dharma_bringup.launch.robot(package)` and
  `sim(package)` replace the template's two launch files; the product's `config/robot.yaml`,
  `stack.yaml` and `sim.yaml` are read from the share of the named package instead of a fixed
  `robot_bringup`. A keyword default that names no launch argument stops the launch.
  `dharma_bringup` declares the stack packages it starts, so a product depends on it alone.

### Removed

- `Include.remappings`: no component used it, and a remapping set by the composition would hide a
  topic name from the README of the package that owns it. A package launch gets its arguments only.
