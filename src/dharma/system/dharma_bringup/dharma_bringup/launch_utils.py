"""Launch-side helpers of robot() and sim() (dharma_bringup.launch)."""

from __future__ import annotations

from dataclasses import replace
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    UnsetLaunchConfiguration,
)
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration

from dharma_bringup import bringup, driver, stack
from dharma_utils.config import entries
from dharma_utils.ros.launch import group

# argument -> the environment variable robot() takes its default from
ENVIRONMENT = {
    'robot_ns': 'ROBOT_NS',
    'robot_driver': 'ROBOT_DRIVER',
    'odometry': 'ODOMETRY',
    'site': 'SITE',
    'sites_dir': 'SITES_DIR',
}


def launch_text(value) -> str:
    """Return a default of Options as launch argument text."""
    return stack.flag(value) if isinstance(value, bool) else str(value)


# name -> (environment variable or None, default, description), generated from stack.Options
ARGUMENTS = {
    e.name: (ENVIRONMENT.get(e.name), launch_text(e.default), e.spec.describe())
    for e in entries(stack.Options)
}
# Arguments only sim.launch.py declares (hidden from the includes like ARGUMENTS).
SIM_ONLY = ('world', 'scenario', 'rviz')


def share(package: str, *path: str) -> str:
    """Return a file in the installed share directory of a package."""
    try:
        root = get_package_share_directory(package)
    except PackageNotFoundError as error:
        raise bringup.BringupError(
            f'package {package!r} is not built in this workspace '
            '(vcs import --recursive src < dharma.repos, then colcon build)'
        ) from error
    return os.path.join(root, *path)


def declare(names, defaults: dict | None = None, env: bool = True) -> list:
    """Return DeclareLaunchArgument actions for ARGUMENTS (env: default from the environment)."""
    defaults = defaults or {}
    actions = []
    for name in names:
        variable, default, description = ARGUMENTS[name]
        default = defaults.get(name, default)
        if env and variable:
            default = os.environ.get(variable) or default  # set but empty: as if unset
        actions.append(DeclareLaunchArgument(name, default_value=default, description=description))
    return actions


def default_robot_params(package: str, sim: bool) -> str:
    """Return the robot file without robot_params: the product's, or the simulated robot's."""
    # dharma_sim's simulated robot has every measured field, so the simulator runs on it before
    # the product's robot is measured.
    if sim:
        return share(stack.SIM[0], 'config', 'robot.yaml')
    return share(package, 'config', 'robot.yaml')


def resolve(arg, package: str, sim: bool = False):
    """Validate the arguments and merge the product's files; return (Options, Wired, notes)."""
    robot_params = bringup.existing_file('robot_params', arg('robot_params'))
    robot_params = robot_params or default_robot_params(package, sim)
    profile, sensors = bringup.robot_description(robot_params)
    files = [share(package, 'config', 'stack.yaml')]
    if sim:
        files.append(share(package, 'config', 'sim.yaml'))
    files.append(bringup.existing_file('params_file', arg('params_file')))
    namespace, wired = driver.topics(arg('robot_ns'), profile.driver)
    method = bringup.described_method(robot_params)
    options = replace(_options(arg, robot_params, sim, method), robot_ns=namespace)
    if namespace != profile.driver.namespace.strip('/'):
        # Nodes that read robot.driver (health's driver check, the simulator) see robot_ns too.
        robot = driver.robot_with_namespace(bringup.load_params(robot_params), namespace)
        options = replace(options, robot_params=bringup.write_params(robot))
    if options.start_mapping and not options.site:
        raise bringup.BringupError('start_mapping:=true needs site:=<name>')
    data = bringup.merge_files(files)
    unknown = bringup.unknown_sections(data, stack.known_sections())
    if options.health:
        names = stack.node_names(options, sim=sim)
        data = bringup.with_expected_nodes(data, stack.HEALTH_NODE, names)
        health_package = stack.COMPONENTS['health'][0]
        health = bringup.load_params(share(health_package, 'config', 'health_params.yaml'))
        defaults = bringup.sensor_topics(health, stack.HEALTH_NODE) or []
        battery = stack.battery_health(wired)
        if battery:
            data = bringup.with_sensor_topic(data, stack.HEALTH_NODE, battery, defaults)
    options = replace(options, params_file=bringup.write_params(data))
    used = ', '.join(f for f in files if f)
    odometry = None if sim else options.odometry  # sim: the simulator is the odometry
    conflicts = bringup.description_conflicts(profile, options.robot_ns, odometry)
    unused = bringup.unused_bringup(bringup.load_params(robot_params))
    notes = [
        LogInfo(
            msg=f'{package}: robot {profile.name} ({profile.kinematics}), ns /{options.robot_ns}, '
            f'lidars {", ".join(name for name, _ in sensors.lidars) or "none"}, '
            f'described odometry {profile.odometry.method or "none"}, '
            f'odometry {options.odometry}, site {options.site or "(from files)"}, '
            f'parameters {robot_params}, {used}'
        ),
        *[LogInfo(msg=f'WARNING no node is called "{n}" (typo?)') for n in unknown],
        *[LogInfo(msg=f'WARNING {c} (the launch value counts)') for c in conflicts],
        *[
            LogInfo(msg=f'WARNING robot file "bringup" {name}: not used yet, start it elsewhere')
            for name in unused
        ],
        *[
            LogInfo(msg=f'WARNING "/**" {name}: on Foxy a node section of the defaults wins')
            for name in bringup.shared_parameters(data)
        ],
    ]
    return options, wired, notes


def _options(arg, robot_params: str, sim: bool, method: str | None = None) -> stack.Options:
    """Return the validated arguments (method: the robot file's; robot_ns, params_file: later)."""
    return stack.Options(
        robot_params=robot_params,
        params_file='',
        robot_driver='' if sim else arg('robot_driver').strip(),
        odometry='external' if sim else bringup.resolve_odometry(arg('odometry'), method),
        use_sim_time=arg('use_sim_time').strip(),
        log_level=arg('log_level').strip() or stack.Options.log_level,
        site=bringup.resolve_site(arg('site')),
        sites_dir=os.path.expanduser(arg('sites_dir').strip()),
        start_mapping=bringup.truthy(arg('start_mapping')),
        fiducials=bringup.truthy(arg('fiducials')),
        fiducials_detector=bringup.resolve_choice('fiducials_detector', arg('fiducials_detector')),
        camera_image=arg('camera_image').strip(),
        camera_info=arg('camera_info').strip(),
        health=bringup.truthy(arg('health')),
        docking=bringup.resolve_flag('docking', arg('docking')),
    )


def isolated(actions: list) -> GroupAction:
    """Return actions in their own scope that the bringup's own arguments never reach."""
    # Humble+ drops every caller configuration (forwarding=False); Foxy cannot, so the bringup's
    # argument names are unset inside the scope too: an include sees only its own arguments.
    hidden = [UnsetLaunchConfiguration(name) for name in (*ARGUMENTS, *SIM_ONLY)]
    return group([*hidden, *actions], scoped=True, forwarding=False)


def include_action(include: stack.Include) -> GroupAction:
    """Return a package launch in its own scope: only its explicit arguments reach it."""
    path = share(include.package, 'launch', include.launch_file)
    source = PythonLaunchDescriptionSource(path)
    launch = IncludeLaunchDescription(source, launch_arguments=include.arguments.items())
    return isolated([launch])


def driver_action(options: stack.Options) -> GroupAction | None:
    """Return the robot driver launch with namespace:=<driver namespace>, or None when unset."""
    driver = bringup.resolve_driver(options.robot_driver)
    if driver is None:
        return None
    package, launch_file = driver
    path = share(package, 'launch', launch_file)
    if not os.path.isfile(path):
        raise bringup.BringupError(f'robot_driver: {path} does not exist')
    # namespace always reaches the driver, even empty: dropped, its own default would apply.
    args = {
        'namespace': options.robot_ns,
        **stack.non_empty({'use_sim_time': options.use_sim_time}),
    }
    source = AnyLaunchDescriptionSource(path)
    launch = IncludeLaunchDescription(source, launch_arguments=args.items())
    return isolated([launch])


def performer(context):
    """Return arg(name) -> the evaluated launch argument."""
    return lambda name: LaunchConfiguration(name).perform(context)
