"""One launch for every product: robot(package) and sim(package) start the stack for it."""

# A product's launch/robot.launch.py:
#     from dharma_bringup.launch import robot
#
#     def generate_launch_description():
#         return robot('my_robot_bringup')
# Its config/robot.yaml (robot() only), stack.yaml and sim.yaml are read from its share.

from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

from dharma_bringup import bringup, product, stack
from dharma_bringup import launch_utils as lu

ROBOT_ARGUMENTS = list(lu.ARGUMENTS)
SIM_ARGUMENTS = [n for n in lu.ARGUMENTS if n not in ('robot_driver', 'odometry')]
SIM_DEFAULTS = {'site': 'mall_loop', 'fiducials': 'false'}  # and sites_dir: see sim_defaults()
# name -> (default, description) of the arguments only sim() declares
SIM_OWN = {
    'world': ('', 'world file or name; empty: mall_loop'),
    'scenario': ('', 'scenario file or name; empty: none'),
    'rviz': (False, 'RViz (dharma_rviz)'),
}
PRODUCT_FILE = ('config', 'bringup.yaml')  # the product's argument defaults


def robot(package: str, **defaults) -> LaunchDescription:
    """Return the whole robot: the driver (robot_driver) and the stack with package's files."""
    _check_defaults('robot', ROBOT_ARGUMENTS, defaults)
    defaults = {**_product_defaults(package)[0], **defaults}
    return LaunchDescription(
        [
            *lu.declare(ROBOT_ARGUMENTS, defaults),
            OpaqueFunction(function=_robot_setup, kwargs={'package': package}),
        ]
    )


def sim(package: str, **defaults) -> LaunchDescription:
    """Return the stack with package's files on the simulated robot of dharma_sim."""
    _check_defaults('sim', [*SIM_ARGUMENTS, *SIM_OWN], defaults)
    shared, block = _product_defaults(package)
    shared = {k: v for k, v in shared.items() if k in SIM_ARGUMENTS}
    # The simulator's own defaults (site, sites_dir) beat the robot's top-level keys.
    defaults = {**shared, **sim_defaults(), **block, **defaults}
    own = [
        DeclareLaunchArgument(
            name, default_value=defaults.get(name, lu.launch_text(default)), description=text
        )
        for name, (default, text) in SIM_OWN.items()
    ]
    return LaunchDescription(
        [
            *lu.declare(SIM_ARGUMENTS, defaults, env=False),
            *own,
            OpaqueFunction(function=_sim_setup, kwargs={'package': package}),
        ]
    )


def sim_defaults() -> dict:
    """Return the simulator's own defaults: SIM_DEFAULTS and dharma_sim's scratch sites_dir."""
    try:  # imported here: a robot without dharma_sim still runs robot()
        from dharma_sim.utils.files import SITES_DIR
    except ImportError as error:
        raise bringup.BringupError(
            "package 'dharma_sim' is not built in this workspace (sim() needs it)"
        ) from error
    return {**SIM_DEFAULTS, 'sites_dir': SITES_DIR}


def sim_outputs(robot_params: str) -> tuple[str, str, str]:
    """Return the simulator's odometry, cloud and IMU topics for the robot file."""
    from dharma_sim.core import interfaces  # imported here, like sim_defaults()
    from dharma_sim.core.config import SimConfig

    # robot.odometry names them; unset, the simulator publishes its own (dharma_sim decides)
    profile, sensors = bringup.robot_description(robot_params)
    lio, imu = profile.odometry, interfaces.described_imu(profile, sensors)
    return (
        lio.topic or interfaces.LIO_ODOMETRY_TOPIC,
        lio.cloud_topic or interfaces.LIO_CLOUD_TOPIC,
        imu[1].topic if imu else SimConfig().imu_topic,
    )


def _check_defaults(launch: str, names: list, defaults: dict) -> None:
    """Fail on a keyword default that names no argument of the launch (a typo)."""
    unknown = sorted(set(defaults) - set(names))
    if unknown:
        raise bringup.BringupError(
            f'{launch}(): no launch argument {", ".join(unknown)}; use {", ".join(names)}'
        )


def _product_defaults(package: str) -> tuple[dict, dict]:
    """Return the product's config/bringup.yaml (defaults, sim: block); empty when absent."""
    sim_own = {name: type(default) for name, (default, _) in SIM_OWN.items()}
    path = lu.share(package, *PRODUCT_FILE)
    return product.product_defaults(path, SIM_ARGUMENTS, sim_own)


def _robot_setup(context, package: str) -> list:
    """Validate the arguments and build the robot driver and the stack."""
    arg = lu.performer(context)
    options, wired, notes = lu.resolve(arg, package)
    driver = lu.driver_action(options)
    actions = [*notes] + ([driver] if driver is not None else [])
    return actions + [
        lu.include_action(i, options.stack_ns) for i in stack.compose(options, wired)
    ]


def _sim_setup(context, package: str) -> list:
    """Start the simulated robot, then the stack against it."""
    arg = lu.performer(context)
    options, wired, notes = lu.resolve(arg, package, sim=True, outputs=sim_outputs)
    rviz = bringup.truthy(arg('rviz'))
    simulator = stack.sim_include(options, arg('world'), arg('scenario'), rviz)
    remaps = stack.sim_remaps(options.stack_ns, sim_outputs(options.robot_params))
    return [
        *notes,
        lu.include_action(simulator, options.stack_ns, remaps),
        *(lu.include_action(i, options.stack_ns) for i in stack.compose(options, wired)),
    ]
