# Changelog

All notable changes to dharma_health. Format: [Keep a Changelog](https://keepachangelog.com), versions
follow [SemVer](https://semver.org).

## [Unreleased]

## [0.2.0] - 2026-10-23

### Added

- Typed `health/status` (`dharma_interfaces/HealthStatus`: level, issues, `speed_scale`) for the
  control mux (`use_health_limit`), and `diagnostics` with one status per checked item (H1).
- Header stamp age per topic, read from the raw bytes, with the clock offset (negative age)
  case (H1).
- TF diagnosis: age of every dynamic edge, telling a source clock offset from load or a stopped
  publisher; the `robot.frames` odom -> base chain (T1-T5).
- Optional NTP offset from `chronyc tracking` (`clock.*`, off by default).
- Safety scan check (stale or blind is an error) and typed odometry, localization and control
  states.
- Degradation rules (`degradation.rules`): warnings request a speed scale, errors 0.
- Typed, validated parameters in sections (`sensors`, `system`, `nodes`, `state`, `tf`, `clock`,
  `degradation`) and the shared `robot.*` profile; `extra_checks` from entry points.
- Launch arguments `robot_params`, `use_sim_time`, `log_level`; the node respawns.
- Unit tests for every check family, node and launch tests, style test, shared tooling and CI.

### Changed

- Package split into `core/` (pure checks and report) and a thin `DharmaNode`.
- Expected nodes are fully qualified names, matched with their namespaces (#13).
- Thermal zones are read from a whitelist of types (CPU, GPU, Tj, x86 package) (#17).
- Diagnostics on `diagnostics` (was `health/diagnostics`), named `health: <item>`.
- Empty launch arguments never override parameter files; missing files fail the launch.
- Depends on dharma_utils and dharma_interfaces; deps.repos at main.

### Fixed

- Health OK while not localized: localization `NONE` is a warning (#9).
- Missing-node check ignored namespaces (#13).
- Unreadable thermal zone, memory or disk reported OK; now "unreadable" warnings (#17).
- A topic at the right rate with old stamps passed (H1).
- Empty rate windows and empty scans handled without division by zero.

### Removed

- The JSON `std_msgs/String` status and the string states it parsed (H1).
- `bridge/protective_field` and `bridge/estop_engaged` inputs (now `control/status`).
- `robot_ns` / `{robot_ns}` topic templates, `diagnostics_topic`, `status_prefix`.
- ament_flake8 / ament_pep257 / ament_copyright tests and `test_node_members.py`.

## [0.1.0] - 2026-10-18

### Added

- Split out of Molly (with the Pashupati history it grew from) as part of the Dharma stack.

### Changed

- Packages renamed `molly_*` → `dharma_*`; default paths under `~/dharma` and `~/.dharma`.
