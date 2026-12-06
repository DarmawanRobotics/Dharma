# Changelog

All notable changes to dharma_console. Format: [Keep a Changelog](https://keepachangelog.com),
versions follow [SemVer](https://semver.org).

## [Unreleased]

### Added

- monitor: the Robot panel names who drives: `Mode: REMOTE (<remote_source>)` as before, and
  `Mode: AUTO (<docking_source>)` while docking drives (the `docking_source` field of
  `ControlStatus`). A `ControlStatus` built before that field shows `Mode: AUTO` as before.

### Changed

- monitor: one line per part of the robot (state badge, the worst problem else what it does),
  a tap or `Enter` shows its details; `[Details]`, `[Menuconfig]`, `[Report]`, `[Quit]` and
  `[Back]` buttons instead of key hints; redrawn once a second, processes scanned only for
  System's details and the report; the CPU share averaged over 3 s, the load shown against the
  cores. A JSON status may carry its `level`.
- menuconfig: a tap selects a line, a second tap opens or edits it; `[Save]`, `[Find]`, `[Help]`,
  `[Default]`, `[Back]`, `[Monitor]`, `[Quit]` buttons; dialogs take taps. Phones' SSH apps work
  without arrow or Tab keys.

### Fixed

- menuconfig: a parameter file section keyed `/**/<node>` (the node under any namespace, the
  form the packages' defaults move to) counts as that node's section. Until now such a section
  was not matched to its node, so the menu showed the dataclass default; a site file section of
  that form is edited in place.
- menuconfig: a section keyed by the node's full name `/<ns>/<node>` (the form Foxy needs, as
  the packages' launch rewrites `/**/<node>` there) or `/**/<ns>/<node>` counts as that node's
  section too, and `/<ns>/**` as the section for every node. A site file edit given a slashed
  node name (`/<node>`, `/**/<node>`) now finds the existing section instead of replacing it
  with a new one that dropped its other values.

## [0.2.0] - 2026-11-15

### Added

- `menuconfig`: the site and env files as a menu of every registered node's typed parameters
  (entry point group `dharma.console`), with the source of each value (default, package file,
  product layers, site, unsaved), checks of type, range, choices and cross-field rules, search,
  help, a reset to the inherited value, saving that keeps comments and makes a `.bak` (through
  `sudo` for files under `/etc`) and an offer to restart the stack.
- `monitor`: control, navigation, localization, health and diagnostics, the battery, the
  computer (CPU, memory, temperatures, Jetson GPU, disk, busiest processes), the newest warnings
  of `/rosout` and product panels of any message type; `r` writes a report file, `--once` prints
  it.
- Product file: the files to edit and watch, layers, restart command, hidden nodes, panels.
