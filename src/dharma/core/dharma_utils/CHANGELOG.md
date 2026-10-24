# Changelog

All notable changes to dharma_utils. Format: [Keep a Changelog](https://keepachangelog.com),
versions follow [SemVer](https://semver.org).

## [Unreleased]

Foxy support: ROS 2 Foxy (Ubuntu 20.04, Python 3.8) next to Humble and Jazzy.

### Added

- `ros.compat`: `init` / `try_shutdown` (repeatable on Foxy), `ExternalShutdownException`,
  `ParameterUninitializedException`, `parameter_descriptor`, `declare_parameter`,
  `parameter_value`, `make_executor`, `create_timer`, `tf_buffer`.
- `ros.launch`: `node()` (respawn, `ros_arguments`) and `group()` (`forwarding`) where supported.
- `config.resolve_annotation` / `config.type_hints`: PEP 604 / 585 hints on Python 3.8.
- `plugins.entry_points(group)` for Python 3.8 to 3.12.
- `math.default_rng`: `numpy.random.default_rng`, or `LegacyGenerator` on numpy < 1.17;
  `LegacyGenerator.integers(dtype=)`.
- `math.default_rngs(seed, n)`: independent child generators (`SeedSequence` on numpy 1.17+).
- `ros.launch.node_overrides(node, values)`: launch arguments win over the package defaults
  file on Foxy too (written under the node's name as well as `/**`).
- `ros.compat.resolve_topic_name(node, name)` (Foxy has no `Node.resolve_topic_name`).
- `testing.check_package` reports what breaks on Python 3.8 / Foxy at runtime (3.9+ builtins and
  keywords, runtime `list[int]`, distro-specific rclpy / launch arguments); `# foxy: ok` skips a
  line.
- CI: Foxy in the build and test matrix.

### Changed

- Every module starts with `from __future__ import annotations`; ruff targets py38 (rule `FA`,
  required import).
- `io.write_tags` checks the pose length itself (no `zip(strict=)`).

### Fixed

- ruff skipped `dharma_utils/log` (exclude pattern `log` matched the package): anchored.
- `safety.sector_points` no longer warns about NaN ranges on old numpy.
- `TfCache` (`DharmaNode.tf`) subscribes to `/tf` and `/tf_static` on every distro: Foxy's
  `TransformListener` used the relative `tf`, so a namespaced node never saw any transform.
- `check_package` reports `np.random.SeedSequence` and `.resolve_topic_name`.

## [0.2.0] - 2026-10-23

### Added

- First release: math (angles, quaternions, SE(3), `Pose2D`, filters, statistics), typed
  configuration, `RobotProfile`, safety model (stopping, swept clearance, sector scans), io
  (atomic files, path guards, routes, sites, fiducials), grid (distance fields, scan matching),
  plugin registry, structured logging (loguru), ROS helpers (`DharmaNode`, `run`, QoS, TF,
  conversions, point clouds, markers, diagnostics) and test helpers.
