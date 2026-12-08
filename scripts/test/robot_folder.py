"""Robot config folders for the tests of new_robot.py and check_robot.py (no robots/ needed)."""

from __future__ import annotations

from pathlib import Path

import yaml

# The shape of robots/example/robot.yaml: nothing measured, the LiDAR and odometry left empty.
EXAMPLE_ROBOT = """\
/**:
  ros__parameters:
    robot:
      name: robot # model, for logs
      kinematics: omni
      # base_height: # measured: m
      frames:
        map: map
        odom: odom
        base: base_link
      driver:
        namespace: robot
        cmd_vel_topic: cmd_vel
        cmd_vel_type: twist # twist | twist_stamped
        odom_topic: odom
        battery_topic: battery
      sensors:
        lidars: [main]
        lidar:
          main:
            topic: "" # required
            type: pointcloud2
            frame: "" # required
        imus: [""]
      odometry:
        method: external
        mode: bridge
        topic: ""
        rate_hz: 0.0 # required
        world_frame: "" # required for bridge
        body_frame: "" # required for bridge
        watch: true
"""
MEASURED_VALUES = {
    'base_height': 0.4,
    'footprint': {'front': 0.4, 'rear': 0.4, 'half_width': 0.25},
    'limits': {
        'max_vx': 1.0,
        'max_vy': 0.5,
        'max_wz': 1.0,
        'max_accel': 1.0,
        'max_decel': 1.5,
        'max_yaw_accel': 2.0,
        'reaction_time': 0.2,
    },
}
FILLED = {
    'sensors': {
        'lidars': ['main'],
        'lidar': {'main': {'topic': '/lidar/points', 'type': 'pointcloud2', 'frame': 'lidar'}},
        'imus': [''],
    },
    'odometry': {
        'method': 'external',
        'mode': 'bridge',
        'topic': '/odom',
        'rate_hz': 50.0,
        'world_frame': 'odom',
        'body_frame': 'base_link',
        'watch': True,
    },
}


def example(root: Path) -> Path:
    """Write an example folder (unmeasured robot.yaml, the other files) under root."""
    folder = root / 'example'
    (folder / 'sites').mkdir(parents=True)
    (folder / 'sites' / '.gitkeep').write_text('')
    (folder / 'robot.yaml').write_text(EXAMPLE_ROBOT)
    (folder / 'bringup.yaml').write_text('fiducials: false\nsim:\n  docking: true\n')
    (folder / 'stack.yaml').write_text('# per-node overrides\n')
    (folder / 'sim.yaml').write_text('# simulator overrides\n')
    return folder


def robot_block(folder: Path) -> dict:
    """Return the robot block of folder/robot.yaml."""
    data = yaml.safe_load((folder / 'robot.yaml').read_text())
    return data['/**']['ros__parameters']['robot']


def write_robot(folder: Path, robot: dict) -> None:
    """Write folder/robot.yaml with this robot block."""
    data = {'/**': {'ros__parameters': {'robot': robot}}}
    (folder / 'robot.yaml').write_text(yaml.safe_dump(data))


def measured(root: Path) -> Path:
    """Write a folder the robot launch takes: the example measured and filled in."""
    folder = example(root)
    robot = robot_block(folder)
    robot.update(MEASURED_VALUES)
    robot.update(FILLED)
    write_robot(folder, robot)
    return folder
