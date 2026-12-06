"""The robot driver's namespace and topics as the bringup uses them (robot.driver)."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.robot import Driver
from robot_bringup import bringup


@dataclass(frozen=True)
class Topics:
    """The driver namespace (no slashes) and its absolute topics ('': the driver has none)."""

    namespace: str
    cmd_vel: str
    odom: str
    battery: str


def topics(robot_ns: str, driver: Driver) -> Topics:
    """Return the driver's topics: the robot_ns argument, else robot.driver.namespace."""
    namespace = bringup.resolve_namespace(robot_ns, driver.namespace)
    cmd_vel = Driver.resolve(namespace, driver.cmd_vel_topic.strip())
    if not cmd_vel:  # control.launch.py would publish cmd_vel in its own namespace
        raise bringup.BringupError(
            'robot.driver.cmd_vel_topic is empty: set the topic the driver reads commands from'
        )
    odom = Driver.resolve(namespace, driver.odom_topic.strip())
    battery = Driver.resolve(namespace, driver.battery_topic.strip())
    return Topics(namespace, cmd_vel, odom, battery)
