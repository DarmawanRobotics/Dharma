# dharma_localization docs

`map → odom` from AprilTags in the camera (detected by `apriltag_ros`): records tag poses, loads the tags of a site, initial pose and reset.

- Nodes, topics, services and parameters: [README](../README.md).
- Defaults live in `config/`. Another marker detector (ArUco) only has to put its marker frames on TF.
- Runs on ROS 2 Humble and Jazzy (CI builds and tests both).
- Versions follow SemVer; products pin a release tag in their `.repos` file.

Longer guides (architecture, tuning, troubleshooting) will be added here.
