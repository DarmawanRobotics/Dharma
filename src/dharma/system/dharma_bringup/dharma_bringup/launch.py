"""One launch for every robot: robot() and sim() start the stack for a robot config folder."""

# ros2 launch dharma_bringup robot.launch.py config:=<folder>   (launch/robot.launch.py: robot())
# ros2 launch dharma_bringup sim.launch.py config:=<folder>     (launch/sim.launch.py: sim())
# The folder (config:=, default DHARMA_ROBOT_CONFIG) holds robot.yaml (robot() only), bringup.yaml,
# stack.yaml, sim.yaml and sites/; every file but robot.yaml is optional. robot(config) and
# sim(config) take the folder as the default of config:=; a package name instead of a folder
# reads that package's share config/ (a product made from the former robot_bringup template).

from __future__ import annotations

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

from dharma_bringup import bringup, folder, params, product, stack
from dharma_bringup import launch_utils as lu
from dharma_utils.config import build, dotted, entries

ROBOT_ARGUMENTS = list(lu.ARGUMENTS)
SIM_ARGUMENTS = [n for n in lu.ARGUMENTS if n not in ('robot_driver', 'odometry')]
SIM_DEFAULTS = {'site': 'mall_loop', 'fiducials': 'false'}  # and sites_dir: see sim_defaults()
# name -> (default, description) of the arguments only sim() declares
SIM_OWN = {
    'world': ('', 'world file or name; empty: mall_loop'),
    'scenario': ('', 'scenario file or name; empty: none'),
    'rviz': (False, 'RViz (dharma_rviz)'),
}
FOLDER_FILE = 'bringup.yaml'  # the robot's argument defaults, in its config folder


def robot(config: str = '', **defaults) -> LaunchDescription:
    """Return the whole robot: the driver (robot_driver) and the stack with the folder's files."""
    _check_defaults('robot', ROBOT_ARGUMENTS, defaults)
    return LaunchDescription(
        [
            config_argument(config),
            OpaqueFunction(function=_folder_defaults, kwargs={'sim': False, 'keywords': defaults}),
            *lu.declare(ROBOT_ARGUMENTS, defaults),
            OpaqueFunction(function=_robot_setup),
        ]
    )


def sim(config: str = '', **defaults) -> LaunchDescription:
    """Return the stack with the folder's files on the simulated robot of dharma_sim."""
    _check_defaults('sim', [*SIM_ARGUMENTS, *SIM_OWN], defaults)
    declared = {**sim_defaults(), **defaults}
    own = [
        DeclareLaunchArgument(
            name, default_value=declared.get(name, lu.launch_text(default)), description=text
        )
        for name, (default, text) in SIM_OWN.items()
    ]
    return LaunchDescription(
        [
            config_argument(config),
            OpaqueFunction(function=_folder_defaults, kwargs={'sim': True, 'keywords': defaults}),
            *lu.declare(SIM_ARGUMENTS, declared, env=False),
            *own,
            OpaqueFunction(function=_sim_setup),
        ]
    )


def config_argument(config: str = '') -> DeclareLaunchArgument:
    """Return the config argument: the robot config folder (default: config, else the variable)."""
    default = config or os.environ.get(folder.CONFIG_ENV, '')
    return DeclareLaunchArgument(
        folder.CONFIG, default_value=default, description=folder.CONFIG_TEXT
    )


def folder_defaults(config: str, sim: bool) -> dict:
    """Return the launch argument defaults of a robot config folder (bringup.yaml, sites/)."""
    shared, block = _product_defaults(config)
    if sim:  # the simulator's own defaults (site, sites_dir) beat the robot's top-level keys
        shared = {k: v for k, v in shared.items() if k in SIM_ARGUMENTS}
        return {**shared, **sim_defaults(), **block}
    sites = folder.config_sites(config)  # the folder's sites/, unless bringup.yaml names another
    return {**({'sites_dir': sites} if sites else {}), **shared}


def sim_defaults() -> dict:
    """Return the simulator's own defaults: SIM_DEFAULTS and dharma_sim's scratch sites_dir."""
    try:  # imported here: a robot without dharma_sim still runs robot()
        from dharma_sim.utils.files import SITES_DIR
    except ImportError as error:
        raise bringup.BringupError(
            "package 'dharma_sim' is not built in this workspace (sim() needs it)"
        ) from error
    return {**SIM_DEFAULTS, 'sites_dir': SITES_DIR}


def sim_interfaces(robot_params: str, stack_params: dict | None = None):
    """Return the simulator's topics and frames as dharma_sim resolves them (its Interfaces)."""
    from ament_index_python.packages import get_package_share_directory

    from dharma_sim.core.config import SimConfig  # imported here, like sim_defaults()
    from dharma_sim.core.interfaces import interfaces

    # sim_robot_node's files in its order: its config/sim.yaml, robot_params, stack_params (the
    # stack's merged file); dharma_sim decides from them, the bringup names no output
    shipped = os.path.join(get_package_share_directory(stack.SIM[0]), 'config', 'sim.yaml')
    data = params.merge(bringup.merge_files([shipped, robot_params]), stack_params or {})
    names = {entry.name for entry in entries(SimConfig)}
    values = {}
    for section in (s for s in data if s in (params.WILDCARD, stack.SIM[2][0])):
        values.update(dotted(data[section]['ros__parameters']))
    cfg = build(SimConfig, {n: v for n, v in values.items() if n in names})
    return interfaces(cfg, *bringup.robot_description(robot_params), driver_given=False)


def sim_outputs(robot_params: str, stack_params: dict | None = None) -> tuple[str, str, str]:
    """Return the simulator's odometry, cloud and IMU topics as dharma_sim resolves them."""
    found = sim_interfaces(robot_params, stack_params)
    return found.lio_topic, found.cloud_topic, found.imu_topic


def sim_estimator(robot_params: str, stack_params: dict | None = None) -> dict:
    """Return the stack nodes' estimator topics and frames for what the simulator publishes."""
    return stack.sim_estimator_params(sim_interfaces(robot_params, stack_params))


def _check_defaults(launch: str, names: list, defaults: dict) -> None:
    """Fail on a keyword default that names no argument of the launch (a typo)."""
    unknown = sorted(set(defaults) - set(names))
    if unknown:
        raise bringup.BringupError(
            f'{launch}(): no launch argument {", ".join(unknown)}; use {", ".join(names)}'
        )


def _product_defaults(config: str) -> tuple[dict, dict]:
    """Return the folder's bringup.yaml (defaults, sim: block); empty when absent."""
    sim_own = {name: type(default) for name, (default, _) in SIM_OWN.items()}
    path = folder.config_file(config, FOLDER_FILE)
    return product.product_defaults(path, SIM_ARGUMENTS, sim_own) if path else ({}, {})


def _folder_defaults(context, sim: bool, keywords: dict) -> list:
    """Set the folder's defaults of the arguments that nothing set before them."""
    # Runs before the declarations: what is set here came from the command line or an including
    # launch. Precedence, first wins: the command line, a set environment variable (robot()
    # only), a keyword of robot() or sim(), the folder's bringup.yaml, the default of Options.
    given = context.launch_configurations
    config = folder.config_folder(lu.performer(context)(folder.CONFIG))
    for name, value in folder_defaults(config, sim).items():
        variable = None if sim else lu.ARGUMENTS.get(name, (None,))[0]
        if name in given or name in keywords or (variable and os.environ.get(variable)):
            continue
        given[name] = value
    return []


def _robot_setup(context) -> list:
    """Validate the arguments and build the robot driver and the stack."""
    arg = lu.performer(context)
    options, wired, notes = lu.resolve(arg, folder.config_folder(arg(folder.CONFIG)))
    driver = lu.driver_action(options)
    actions = [*notes] + ([driver] if driver is not None else [])
    return actions + [
        lu.include_action(i, options.stack_ns) for i in stack.compose(options, wired)
    ]


def _sim_setup(context) -> list:
    """Start the simulated robot, then the stack against it."""
    arg = lu.performer(context)
    config = folder.config_folder(arg(folder.CONFIG))
    options, wired, notes = lu.resolve(
        arg, config, sim=True, outputs=sim_outputs, estimator=sim_estimator
    )
    rviz = bringup.truthy(arg('rviz'))
    simulator = stack.sim_include(options, arg('world'), arg('scenario'), rviz)
    outputs = sim_outputs(options.robot_params, bringup.merge_files([options.params_file]))
    remaps = stack.sim_remaps(options.stack_ns, outputs)
    return [
        *notes,
        lu.include_action(simulator, options.stack_ns, remaps),
        *(lu.include_action(i, options.stack_ns) for i in stack.compose(options, wired)),
    ]
