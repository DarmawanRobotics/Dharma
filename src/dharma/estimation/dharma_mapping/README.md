<div align="center">

# dharma_mapping

**Occupancy maps recorded from LiDAR-inertial odometry, and sites: one directory per mapped place
with its map, the tags that anchor it, its points of interest, tours and routes.**

[![CI](https://github.com/DarmawanRobotics/dharma_mapping/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_mapping/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Sites](#sites) · [Nodes](#nodes) · [Launch](#launch) · [Build](#build) · [Docs](docs/README.md)

</div>

---

## Sites

```
<sites_dir>/<site>/
├── map.yaml, map.pgm   occupancy map (map_server format)
├── tags.json           AprilTag map poses (localization/record_tags)
├── pois.json           points of interest, dharma_interfaces/Poi fields
├── tours.json          tours, dharma_interfaces/Tour fields
└── routes/             taught routes
```

Localization stays tag based: a site's map frame is the frame its tags were recorded in. Mapping
a new site takes the current map frame; continuing a site needs the robot localized on one of its
tags first, or `reset` to start it over (the old files move to `backup-<time>/`).

## Nodes

| Node | Role |
|---|---|
| `grid_mapper_node` | log-odds occupancy grid from `/cloud_registered_body` while mapping: an obstacle band around the robot's height in the gravity-aligned map frame, free space carved by 2D rays |
| `site_manager_node` | owns the active site and its files, the only publisher of `/map`; switches the tags file of localization with the site |

<details>
<summary><b>Topics and services</b></summary>

| Interface | Type | |
|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid`, latched | the site map, or the live grid while mapping |
| `site/status`, `site/pois`, `site/tours` | `SiteStatus`, `PoiArray`, `TourArray`, latched | |
| `mapping/status` | `dharma_interfaces/MappingStatus`, latched | |
| `site/list`, `site/load` | `ListSites`, `LoadSite` | another site resets localization |
| `site/save_poi`, `site/delete_poi` | `SavePoi` (`at_robot_pose`), `DeleteById` | |
| `site/save_tour`, `site/delete_tour` | `SaveTour`, `DeleteById` | |
| `mapping/start`, `mapping/stop`, `mapping/save` | `StartMapping`, `std_srvs/Trigger` | |

Names of sites, POIs and tours are `^[a-z0-9][a-z0-9_-]{0,47}$`. JSON files are written atomically,
with a `.bak`. Parameters: [config/mapping_params.yaml](config/mapping_params.yaml).

</details>

## Launch

```bash
ros2 launch dharma_mapping mapping.launch.py sites_dir:=~/maps
ros2 service call /mapping/start dharma_interfaces/srv/StartMapping "{site: lobby, reset: true}"
ros2 service call /mapping/save std_srvs/srv/Trigger
ros2 service call /site/save_poi dharma_interfaces/srv/SavePoi "{poi: {name: Fountain}, at_robot_pose: true}"
```

## Build

Needs [`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces), pulled in by `deps.repos`.

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_mapping.git
vcs import . < dharma_mapping/deps.repos           # dharma_interfaces
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one repository per part:
[interfaces](https://github.com/DarmawanRobotics/dharma_interfaces) ·
[odometry](https://github.com/DarmawanRobotics/dharma_odometry) ·
[localization](https://github.com/DarmawanRobotics/dharma_localization) ·
[perception](https://github.com/DarmawanRobotics/dharma_perception) ·
**mapping** ·
[navigation](https://github.com/DarmawanRobotics/dharma_navigation) ·
[health](https://github.com/DarmawanRobotics/dharma_health) ·
[rviz](https://github.com/DarmawanRobotics/dharma_rviz) ·
[sim](https://github.com/DarmawanRobotics/dharma_sim).

A robot product pins released versions in its `.repos` file (vcstool) and passes its robot and
site values in its own parameter files, on top of the package defaults in `config/`. Releases
follow SemVer, see [CHANGELOG.md](CHANGELOG.md).

dharma_mapping is released under the [Apache License 2.0](LICENSE).
