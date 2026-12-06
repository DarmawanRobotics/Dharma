<div align="center">

# dharma_console

**menuconfig for a robot's site and env files, and a live monitor of the stack and the computer,
in any terminal (SSH included).**

[![CI](https://github.com/DarmawanRobotics/dharma_console/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/dharma_console/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy%20%7C%20Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04%20%7C%2022.04%20%7C%2024.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/server)
![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.12-3776AB?logo=python&logoColor=white)
[![Dharma](https://img.shields.io/badge/stack-Dharma-4A78C2)](#dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[menuconfig](#menuconfig) · [monitor](#monitor) · [Product file](#product-file) ·
[Registering nodes](#registering-nodes) · [Build](#build)

</div>

---

```bash
ros2 run dharma_console menuconfig --product <product file>
ros2 run dharma_console monitor --product <product file>
ros2 run dharma_console monitor --product <product file> --once > report.txt
```

Both screens are one program: the `[Monitor]` / `[Menuconfig]` button (or `<Tab>`) switches
between them. Everything is a tap away: lines and the `[buttons]` at the bottom take a tap or a
click (a phone's SSH app, a mouse), the keys below do the same. A product wraps them in its own
command (Pashupati: `scripts/console.sh`), with its product file and its ROS environment.

## menuconfig

The menu is built from every installed package that [registers its nodes](#registering-nodes):
sections (Navigation, Control, Perception, Localization, Odometry, Mapping, Health, Simulation,
then the product's), one submenu per node, one per parameter group (`path_shift --->`), then the
values. Every value is typed and checked against the node's configuration dataclass (type,
range, choices, cross-field checks) before it is accepted, so the stack never starts on a value
the node would refuse.

```
[*] enabled                                      default
(0.05) clearance                                 stack.yaml
(20.0) rate_hz                                   site
(0.4) stop_margin                                changed
```

The tag on the right is where the value comes from, lowest first: `default` (the dataclass),
the package's own parameter file, the product's files (`layers`), `site` (the site file, the only
file menuconfig writes) and `changed` (not saved yet). Setting a value back to the inherited one
removes it from the site file, so the site file only holds what this robot changes.

In every one of these files a node's section may be keyed `/**/<node>` (the node under any
namespace) or by the node's full name `/<namespace>/<node>`, where `<namespace>` is the product's
`namespace` (`--ns`); `/**` and `/<namespace>/**` hold what applies to every node. Without a
namespace, `<node>` and `/<node>` name the node too. Under a namespace they do not: ROS reads them
as a node outside any namespace, so such a section is not applied to the robot's node. The menu
never shows its values as the node's values and warns with the section's key and the key to use
instead, `/**/<node>` (on Foxy the full name). The same holds for a node in a sub-namespace of the
robot: under the namespace `m20`, `/**/front/lidar` and `/m20/front/lidar` are the robot's
`front/lidar`, while `/front/lidar` is a node outside the robot's namespace. A section under any
other namespace is a node of its own. A new section menuconfig writes is keyed `/**/<node>`, as the
packages' default files are (on Foxy by the full name, see below), and a node in a sub-namespace by
its full name (`/m20/front/lidar`); a section that already exists in the site file keeps its key
when menuconfig edits it.
A file may hold only one section per node: menuconfig refuses a file with two (say `<node>` and
`/**/<node>`), because which one wins differs between distros and an edit would reach only one.

Foxy matches a section only by `/**` or by the node's full name. The `dharma_utils` launch helper
rewrites the `/**/<node>` sections of the packages' default files for Foxy, but not those of the
product and site files. On Foxy (`dharma_utils.ros.launch.WILDCARD_SECTIONS` is false) menuconfig
therefore writes a new section under the node's full name (`/<namespace>/<node>`, or `/<node>`
without a namespace), and gives that key in its warnings. A `/**/<node>` section of a product or
site file is a node of its own there: the menu never shows its values as the node's values and
warns that the section is not applied, with the full name to key it by.

A tap selects a line, a second tap on it opens or edits it (`Enter`); the buttons are
`[Save]`, `[Find]`, `[Help]`, `[Default]`, `[Back]`, `[Monitor]` and `[Quit]`. Dialogs take taps
too (`[OK]`, `[Cancel]`, `[Close]`, a choice); a value is still typed on the keyboard.

| Key                |                                                              |
| ------------------ | ------------------------------------------------------------ |
| arrows, PgUp, PgDn | move                                                         |
| `Enter`            | open a menu, edit a value (a list: `a, b, c`), pick a choice |
| `Space`            | toggle a `[*]` switch                                        |
| `/`                | search names and descriptions                                |
| `?`                | what the value does, its unit and range, the value per layer |
| `d`                | back to the inherited value                                  |
| `s`                | save: the changes, then the files, then an offer to restart  |
| `Esc`, `q`, left   | back; at the top: quit (asks when there are unsaved changes) |

Saving keeps the site file's comments, order and quoting (ruamel.yaml round trip) and writes a
`.bak` copy first. A file this user cannot write (`/etc/...`) is installed through `sudo` with its
mode and owner kept; the terminal asks for the password. The env file (`KEY=value`, read by bash
and systemd) is edited line by line under _Launch options_, documented by the comments of the
product's example file. Nodes and parameters no package describes (a vendor driver, FAST-LIO)
are still listed, typed by their value, under _Other nodes_.

## monitor

One screen instead of `top`, `ros2 topic hz` and `ros2 topic echo`, readable for anyone: one
line per part of the robot with its state (`[ OK ]`, `[WARN]`, `[ERR ]`) and the worst problem,
else what it does now. A tap on a line (or `Enter`) shows that part in detail, `[Back]` (or
`Esc`) returns:

```
 Pashupati                                                    16:24:22
 [ OK ] Robot         Mode: AUTO, E-stop: released
 [ OK ] Navigation    Route: FOLLOWING, waypoint 120/300, 40.2 m to go
 [WARN] Health        /livox/lidar 8.2 Hz, expected 10
 [ OK ] System        CPU 34 % (3 s), load 2.06 / 8 cores, Memory 3.1 / 15.3 GB
 [Details] [Menuconfig] [Report] [Quit]
```

| Panel        | From                                                                                   |
| ------------ | -------------------------------------------------------------------------------------- |
| Robot        | `control/status` (mode, driver, e-stop, protective field), battery (`battery_topic`)   |
| Navigation   | `navigation/status`, `planner/status`, `docking/status`                                |
| Localization | `localization/status`, `odometry/status`, `odometry/trip`, `site/status`               |
| Health       | `health/status` and every check of `diagnostics` (sensor rates, TF ages, nodes, clock) |
| System       | this computer: CPU, memory, temperatures, Jetson GPU, disk, the busiest processes      |
| product      | any message on any topic, field by field (`panels` of the product file)                |
| Warnings     | the newest warnings and errors of `/rosout`                                            |

The CPU share is averaged over 3 s; the load is the 1-minute average of the processes running
or waiting for a core, shown against the number of cores (below it nothing waits). The monitor
redraws once a second and scans the processes (the busiest ones) only while System is shown in
detail or a report is written, so it stays light on a Jetson. A product panel of a
`std_msgs/String` with a JSON object shows its keys; a `level` key (`ok`, `warn`, `error`) is its
state.

`[Report]` (or `r`) writes a report (every panel, the whole log since start and the product's
`report_commands`) to `report_dir` and shows where: send it, or a screenshot, to whoever debugs
the robot. `--once` prints the same report and exits.

## Product file

YAML; relative paths are relative to the file, `~` and `$VARS` are expanded. Command line options
(`--site`, `--env`, `--env-example`, `--layer`, `--restart`, `--ns`) override it.

| Key               | Default   | What                                                       |
| ----------------- | --------- | ---------------------------------------------------------- |
| `title`           | `Dharma`  | shown in the header and the report name                    |
| `site_file`       |           | the parameter file menuconfig writes                       |
| `env_file`        |           | the env file of _Launch options_ (none: no such menu)      |
| `env_example`     |           | its documented example                                     |
| `layers`          | `[]`      | parameter files below the site file, lowest first          |
| `restart`         |           | command offered after saving                               |
| `hide`            | `[]`      | nodes left out of the menu (not run by this product)       |
| `namespace`       |           | the stack's namespace                                      |
| `battery_topic`   | `battery` | `sensor_msgs/BatteryState`                                 |
| `report_dir`      | `~`       | where `r` writes the report                                |
| `report_commands` | `[]`      | shell commands whose output the report adds                |
| `panels`          | `[]`      | extra monitor panels: `{title, topic, type: pkg/msg/Type}` |

See [`config/console.example.yaml`](config/console.example.yaml).

## Registering nodes

A package lists its nodes in a small module and names it in `setup.py`; the data is plain Python,
so the package does not depend on dharma_console:

```python
# my_package/console.py
from my_package.core.config import FollowerConfig


def nodes() -> dict:
    """Return this package's nodes for the Dharma console."""
    return {
        'package': 'my_package',
        'defaults': ['config/my_package.yaml'],  # the package's parameter file, in its share
        'nodes': [
            {'node': 'follower_node', 'section': 'Navigation', 'configs': [(FollowerConfig, '')]},
        ],
    }
```

```python
# setup.py
entry_points = ({'dharma.console': ['my_package = my_package.console:nodes']},)
```

`configs` are `(dataclass, parameter prefix)` pairs, as the node passes them to
`declare_config`. A node without configs (a third-party node) only places its raw parameters in
a section. A provider that fails to load is reported at start, never fatal.

## Build

Needs [`dharma_utils`](https://github.com/DarmawanRobotics/dharma_utils),
[`dharma_interfaces`](https://github.com/DarmawanRobotics/dharma_interfaces) and
[`dharma_health`](https://github.com/DarmawanRobotics/dharma_health) (its system readers), pulled
in by `deps.repos`, and `python3-ruamel.yaml` (rosdep).

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone git@github.com:DarmawanRobotics/dharma_console.git
vcs import . < dharma_console/deps.repos          # dharma_utils, dharma_interfaces, dharma_health
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && colcon test
```

## Dharma

Part of **Dharma**, a robot-agnostic ROS 2 autonomy stack with one repository per part:
[utils](https://github.com/DarmawanRobotics/dharma_utils) ·
[interfaces](https://github.com/DarmawanRobotics/dharma_interfaces) ·
[odometry](https://github.com/DarmawanRobotics/dharma_odometry) ·
[localization](https://github.com/DarmawanRobotics/dharma_localization) ·
[perception](https://github.com/DarmawanRobotics/dharma_perception) ·
[mapping](https://github.com/DarmawanRobotics/dharma_mapping) ·
[navigation](https://github.com/DarmawanRobotics/dharma_navigation) ·
[health](https://github.com/DarmawanRobotics/dharma_health) ·
**console** ·
[rviz](https://github.com/DarmawanRobotics/dharma_rviz) ·
[sim](https://github.com/DarmawanRobotics/dharma_sim).

Releases follow SemVer, see [CHANGELOG.md](CHANGELOG.md). dharma_console is released under the
[Apache License 2.0](LICENSE).
