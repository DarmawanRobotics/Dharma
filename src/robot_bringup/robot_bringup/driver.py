"""The robot driver's namespace and topics as the bringup uses them (robot.driver)."""

# python3 -m robot_bringup.driver <robot file> [robot_ns]: the same topics as shell assignments,
# for the tmux layouts that start the package launches without robot.launch.py.

from __future__ import annotations

from dataclasses import dataclass
import shlex
import sys

from dharma_utils.robot import Driver
from robot_bringup import bringup, stack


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


def shell(robot_params: str, robot_ns: str = '') -> str:
    """Return the driver namespace and the package launch topics as shell assignments."""
    profile, _ = bringup.robot_description(robot_params)
    t = topics(robot_ns, profile.driver)
    options = stack.Options(
        robot_params,
        '',
        robot_ns=t.namespace,
        cmd_vel_topic=t.cmd_vel,
        odom_topic=t.odom,
        battery_topic=t.battery,
    )
    arguments = stack.component_arguments(options)  # the values robot.launch.py passes
    values = {
        'DRIVER_NS': t.namespace,
        'DRIVER_CMD_VEL': arguments['control']['cmd_vel_topic'],
        'DRIVER_LEG_ODOM': arguments['odometry']['leg_odom_topic'],
        'DRIVER_NAV_ODOM': arguments['navigation']['odom_topic'],
        'DRIVER_NAV_BATTERY': arguments['navigation']['battery_topic'],
    }
    return '\n'.join(f'{name}={shlex.quote(value)}' for name, value in values.items())


def main(argv: list[str] | None = None) -> int:
    """Print the shell assignments of a robot file; 1 with the reason when it is invalid."""
    argv = sys.argv[1:] if argv is None else argv
    if not 1 <= len(argv) <= 2:
        print('usage: python3 -m robot_bringup.driver <robot file> [robot_ns]', file=sys.stderr)
        return 2
    try:
        print(shell(*argv))
    except bringup.BringupError as error:
        print(f'robot_bringup.driver: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
