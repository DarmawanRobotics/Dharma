# Changelog

All notable changes to dharma_neupan. Format: [Keep a Changelog](https://keepachangelog.com), versions
follow [SemVer](https://semver.org).

## [Unreleased]

### Added

- The package: NeuPAN as the path controller `neupan` of the path follower (entry point group
  `dharma.controllers`), for omni robots, first the DEEP Robotics Lynx S10 Pro. Every tick it
  keeps the safety scan's points near the body (one per voxel, the nearest first), picks a free
  lane beside the route as NeuPAN's initial path, solves NeuPAN (DUNE + NRMP) at most every
  `neupan.solve_period`, drives along NeuPAN's plan between solves too (its velocity at that
  moment plus `neupan.plan_gain` per metre off it), caps the speed along the route to the
  follower's and the part across it on its own to the robot's `max_vy` (a swerve onto its lane
  keeps the forward part), turns it into the body frame, never backs off along the route, solves
  anew after a pause or hold (its clock runs on: the follower's `idle` hook) and holds the robot
  (`ok: false`) when a solve fails, stops itself or takes longer than `neupan.max_solve_ms`. It
  plans (`planned`, the bridge's controller plan stream) and reports
  `{solve_ms, min_distance, ok, lane}` (`status`, the bridge state's `neupan`); the follower
  counts off path and progress from its `lane` once the robot comes near it; with
  `neupan.own_avoidance` (default) the follower's path shift does not run for it. The S10's DUNE
  model (`models/s10_dune.pth`, 0.84 x 0.46 m) installs to `share/dharma_neupan/models`; a model
  whose `.json` names another body than `robot.footprint` is refused. NeuPAN (GPL-3.0), PyTorch
  and cvxpy are not dependencies of the package: installed with pip (README, Install) they make
  the controller available, without them it is not offered and `controller: neupan` is refused
  with the reason. Released under Apache-2.0 as the rest of Dharma; NeuPAN is never copied
  into it (README, License).
- It reports the heading error its yaw rate turns toward (`heading_error`), so the follower's
  `turn.pivot_min_rate` raises its turn in place while the follower holds the translation.

## [0.4.0] - 2026-12-08

Not part of this release: the package came after it, at the version of the stack.
