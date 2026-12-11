# Changelog

All notable changes to dharma_gz. Format: [Keep a Changelog](https://keepachangelog.com), versions
follow [SemVer](https://semver.org).

## [Unreleased]

### Added

- The DEEP Robotics Lynx S10 Pro in Gazebo Sim (Harmonic) with the stack of the robot
  (`s10_gz.launch.py`): the S10 model (footprint, LiDAR guards, U bars, legs; two hemispherical
  Airy heads as `gpu_lidar`; the IMU at `imu_link`), `cloud_merge_node` (the vendor's
  `/LIDAR/POINTS` from both heads, straight from Gazebo transport), `s10_shim_node` (the
  driver's `/s10` topics with its clamps, delay and acceleration limits), a mall world,
  scenarios of people triggered by where the robot is, the judge (contacts with the hull, near
  misses, least clearance) and `trial` (load a route, AUTO, start, report).
