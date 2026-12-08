# Changelog

All notable changes to dharma_console. Format: [Keep a Changelog](https://keepachangelog.com),
versions follow [SemVer](https://semver.org).

## [Unreleased]

### Changed

- The monitor's docking panel shows, at a charging point, the distance to it, the yaw error and
  the robot's `charge_state` instead of the dock tag.

## [0.4.0] - 2026-12-08

### Changed

- An empty-string choice is shown as `""` in the choice list and the help line, so the default
  of a parameter such as navigation's `controller` or `avoidance_mode` (empty: chosen from
  `robot.kinematics`) is a visible entry and not a blank row.

### Fixed

- Saving reports only the cross-field problems an edit adds. A problem the saved values already
  have, such as a value the launch derives and the files leave empty (perception's input from the
  robot file), no longer blocks every edit of that node.

## [0.3.0] - 2026-12-07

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
- menuconfig: a section keyed by the node's full name `/<namespace>/<node>` or
  `/**/<namespace>/<node>`, where `<namespace>` is the product's `namespace` (`--ns`), counts as
  that node's section, and `/<namespace>/**` as the section for every node. Until now such a
  section was not matched to its node, so the menu showed the value of a lower file or the
  dataclass default. A section under any other namespace stays a node of its own. Under the
  namespace, `/**/front/lidar` and `/<namespace>/front/lidar` are the robot's `front/lidar` and
  `/front/lidar` is a node outside it; a new section of such a node gets its full name.
- menuconfig: for a robot under a namespace, a `<node>` or `/<node>` section no longer counts as
  that node's section. ROS reads such a key as a node outside any namespace, so the section is
  not applied to the robot's node; until now the menu showed its values as the node's values.
  menuconfig now warns with the section's key and the key to use, `/**/<node>`.
- menuconfig on Foxy: a new site file section is keyed by the node's full name
  (`/<namespace>/<node>`, or `/<node>` without a namespace), the only form besides `/**` that
  Foxy matches, and a `/**/<node>` section of a product or site file no longer counts as the
  node's section there. Such a section never reached the node on Foxy, yet the menu showed its
  values; menuconfig now warns that it is not applied and gives the full name. The packages'
  default files are not affected: the launch helper rewrites them for Foxy.
- menuconfig: a new site file section is keyed `/**/<node>`, as the packages' default files are.
  Until now it was keyed `<node>`, which does not reach a node under a namespace.
- menuconfig: a parameter file with two sections of one node (for example `<node>` and
  `/**/<node>`) is refused with an error naming both keys. Until now their values were merged,
  so the menu could show a value the robot does not get, and an edit or a reset reached only one
  of the two sections. A product or package file of that kind is reported and left out; a site
  file of that kind stops menuconfig.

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
