"""The whole robot in one launch: the Dharma stack with a robot config folder."""

# ros2 launch dharma_bringup robot.launch.py config:=~/dharma_robots/my_robot
# ros2 launch dharma_bringup robot.launch.py config:=<folder> robot_driver:=my_driver site:=lobby
# ros2 launch dharma_bringup robot.launch.py config:=<folder> site:=lobby start_mapping:=true
# config defaults to DHARMA_ROBOT_CONFIG; the folder's robot.yaml, bringup.yaml, stack.yaml and
# sites/ are read (dharma_bringup.launch.robot).

from __future__ import annotations

from dharma_bringup.launch import robot


def generate_launch_description():
    """Return the robot driver (robot_driver) and the stack."""
    return robot()
