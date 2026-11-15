# Changelog

All notable changes to dharma_console. Format: [Keep a Changelog](https://keepachangelog.com),
versions follow [SemVer](https://semver.org).

## [Unreleased]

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
