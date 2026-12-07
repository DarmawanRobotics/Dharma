"""The robot driver's namespace and topics as the launch uses them (robot.driver, no ROS)."""

from __future__ import annotations

from dharma_bringup.bringup import BringupError, resolve_namespace
from dharma_bringup.params import WILDCARD, merge
from dharma_bringup.stack import Wired
from dharma_utils.robot import Driver


def topics(robot_ns: str, driver: Driver) -> tuple[str, Wired]:
    """Return (namespace, Wired) of the driver: the robot_ns argument, else its namespace."""
    namespace = resolve_namespace(robot_ns, driver.namespace)
    cmd_vel = Driver.resolve(namespace, driver.cmd_vel_topic.strip())
    if not cmd_vel:  # control.launch.py would publish cmd_vel in its own namespace
        raise BringupError(
            'robot.driver.cmd_vel_topic is empty: set the topic the driver reads commands from'
        )
    odom = Driver.resolve(namespace, driver.odom_topic.strip())
    battery = Driver.resolve(namespace, driver.battery_topic.strip())
    return namespace, Wired(cmd_vel, odom, battery)


def robot_with_namespace(robot: dict, namespace: str) -> dict:
    """Return a robot file with robot.driver.namespace replaced (a robot_ns argument)."""
    driver = {'robot': {'driver': {'namespace': namespace}}}
    return merge(robot, {WILDCARD: {'ros__parameters': driver}})
