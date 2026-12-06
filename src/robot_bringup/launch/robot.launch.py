"""The whole robot in one launch: the Dharma stack with this product's configuration."""

# ros2 launch robot_bringup robot.launch.py
# ros2 launch robot_bringup robot.launch.py robot_driver:=my_robot_driver site:=lobby
# ros2 launch robot_bringup robot.launch.py site:=lobby start_mapping:=true
# dharma_bringup reads config/robot.yaml, stack.yaml and bringup.yaml of this package.

from __future__ import annotations

from dharma_bringup.launch import robot


def generate_launch_description():
    """Return the robot driver (robot_driver) and the stack."""
    return robot('robot_bringup')
