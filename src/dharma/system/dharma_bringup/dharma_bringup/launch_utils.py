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
from launch_ros.actions import PushRosNamespace, SetRemap

from dharma_bringup import bringup, driver, folder, params, stack, wiring
from dharma_bringup import tuning as robot_tuning
from dharma_utils.config import entries
from dharma_utils.ros.launch import group

# argument -> the environment variable robot() takes its default from
ENVIRONMENT = {
    'robot_ns': 'ROBOT_NS',
    'stack_ns': 'STACK_NS',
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
            '(colcon build from the Dharma workspace root)'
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


def resolve(arg, config: str, sim: bool = False, outputs=None, estimator=None):
    """Validate the arguments and merge the folder's files; return (Options, Wired, notes)."""
    # outputs(robot_params, params): the simulator's odometry, cloud and IMU topics, which stay
    # at the root (sim only; launch.sim_outputs). estimator(robot_params, params): the stack's
    # estimator names for them, laid over dharma_sim's stack.yaml (launch.sim_estimator)
    robot_params = bringup.existing_file('robot_params', arg('robot_params'))
    robot_params = robot_params or folder.robot_file(config, sim)
    profile, sensors = bringup.robot_description(robot_params)
    tuning, tuned = robot_tuning.tuning_file(sim)
    files, written = merged_files(arg, config, sim, robot_params, estimator, tuning)
    namespace, wired = driver.topics(arg('robot_ns'), profile.driver)
    method = bringup.described_method(robot_params)
    options = replace(_options(arg, robot_params, sim, method), robot_ns=namespace)
    if namespace != profile.driver.namespace.strip('/'):
        # Nodes that read robot.driver (health's driver check, the simulator) see robot_ns too.
        robot = driver.robot_with_namespace(bringup.load_params(robot_params), namespace)
        options = replace(options, robot_params=bringup.write_params(robot))
    if options.start_mapping and not options.site:
        raise bringup.BringupError('start_mapping:=true needs site:=<name>')
    data, derived, wired_params, warnings = written, [], None, []
    if not sim:  # the simulator is described by its own parameters
        options, wired, wired_params, preset_nodes, warnings = wire(options, wired)
        derived = wiring.overridden(wired_params.params, written)
        data = params.merge(params.merge(preset_nodes, wired_params.params), written)
    unknown = bringup.unknown_sections(data, stack.known_sections())
    if options.health:
        data = health_data(data, options, written, wired, wired_params, outputs, sim)
        warnings = [*warnings, *(wired_params.warnings if wired_params else [])]
    options = replace(options, params_file=bringup.write_params(params.wildcard_sections(data)))
    odometry = None if sim else options.odometry  # sim: the simulator is the odometry
    conflicts = bringup.description_conflicts(profile, options.robot_ns, odometry)
    warnings = [
        *(f'no node is called "{n}" (typo?)' for n in unknown),
        *(f'{c} (the launch value counts)' for c in conflicts),
        *warnings,
        *(f'{n}: a parameter file replaces the value of the robot file' for n in derived),
        *(f'"/**" {n}: on Foxy a node section of the defaults wins'
          for n in bringup.shared_parameters(data)),
        *tuned, *(f'margins: {m}' for m in robot_tuning.margins(tuning, files, robot_params, sim)),
    ]  # fmt: skip
    summary = (
        f'{config or "no config folder"}: robot {profile.name} ({profile.kinematics}), '
        f'ns /{options.robot_ns}, '
        f'stack /{options.stack_ns}, '
        f'lidars {", ".join(name for name, _ in sensors.lidars) or "none"}, '
        f'described odometry {profile.odometry.method or "none"}, '
        f'odometry {options.odometry}, site {options.site or "(from files)"}, '
        f'parameters {robot_params}, {", ".join(f for f in files if f)}'
    )
    notes = [LogInfo(msg=summary), *(LogInfo(msg=f'WARNING {w}') for w in warnings)]
    return options, wired, notes


def merged_files(
    arg, config: str, sim: bool, robot_params: str, estimator, tuning: str = ''
) -> tuple:
    """Return the parameter files in merge order ('': absent) and their merged node sections."""
    files = [folder.config_file(config, 'stack.yaml')]
    if sim:  # the simulated robot's stack parameters, then the folder's simulator overrides
        files.append(share(stack.SIM[0], 'config', 'stack.yaml'))
    derived_at = len(files)  # the simulator's estimator names go here: the folder's win
    if sim:
        files.append(folder.config_file(config, 'sim.yaml'))
    files.append(tuning)  # the robot's tuning file: over the folder's, under params_file
    files.append(bringup.existing_file('params_file', arg('params_file')))
    written = bringup.merge_files(files)
    if estimator is None:
        return files, written
    names = params.node_sections(estimator(robot_params, written))
    before, after = files[:derived_at], files[derived_at:]
    merged = params.merge(bringup.merge_files(before), names)
    return files, params.merge(merged, bringup.merge_files(after))


def health_data(data: dict, options, written: dict, wired, wired_params, outputs, sim: bool):
    """Return data with the health monitor's expected nodes, topics, rules and TF edges."""
    data = bringup.with_expected_nodes(data, stack.HEALTH_NODE, stack.node_names(options, sim=sim))
    data = with_health(data, written, wired, wired_params)
    topics = bringup.sensor_topics(data, stack.HEALTH_NODE)
    if outputs is not None and options.stack_ns and topics:
        topics = stack.sim_sensor_topics(topics, outputs(options.robot_params, written))
        health = {'sensors': {'topics': topics}}
        data = params.merge(data, {stack.HEALTH_NODE: {'ros__parameters': health}})
    return data


def with_health(data: dict, written: dict, wired: stack.Wired, out) -> dict:
    """Return data with the health topics, rules and TF edges of the robot file (out: Wiring)."""
    # The package keys its defaults '<node>' or '/**/<node>': one section either way.
    package = stack.COMPONENTS['health'][0]
    health = params.node_sections(
        bringup.load_params(share(package, 'config', 'health_params.yaml'))
    )
    defaults = bringup.sensor_topics(health, stack.HEALTH_NODE) or []
    if out is not None:
        product = written.get(stack.HEALTH_NODE, {}).get('ros__parameters', {})
        package_values = health.get(stack.HEALTH_NODE, {}).get('ros__parameters', {})
        defaults, rules, relays = wiring.health_lists(
            {**product.get('sensors', {}), **product.get('degradation', {})},
            package_values.get('degradation', {}),
            out,
        )
        lists = {'sensors': {'topics': defaults}, 'degradation': {'rules': rules}}
        if relays:  # an empty list has no parameter type
            lists['sensors']['relays'] = relays
        edges = product.get('tf', {}).get('edges') or []
        edges = wiring.unite([e for e in edges if e], out.tf_edges, str)
        if edges:  # an empty list has no parameter type
            lists['tf'] = {'edges': edges}
        data = params.merge(data, {stack.HEALTH_NODE: {'ros__parameters': lists}})
    battery = stack.battery_health(wired)
    if battery:
        data = bringup.with_sensor_topic(data, stack.HEALTH_NODE, battery, defaults)
    return data


def wire(options: stack.Options, wired: stack.Wired):
    """Return (options, wired, Wiring, preset node sections) of the robot file and its preset."""
    # The estimator's preset sits under the robot file, which is written once more with it, so
    # every node reads what the estimator publishes from robot.odometry (the method's descriptor).
    robot = bringup.load_params(options.robot_params)
    method = bringup.odometry_methods().get(options.odometry)
    preset = method_preset(method)
    under = wiring.under_robot(preset, method.publishes if method and not method.preset else {})
    robot_params = options.robot_params
    if under is not None:
        robot_params = bringup.write_params(wiring.robot_with_preset(robot, under))
    profile, sensors = bringup.robot_description(robot_params)
    notes = []
    if preset is None:  # no preset fills robot.odometry: the robot file must
        notes = wiring.check_watched(profile, options.odometry, method)
    spec = wiring.read_preset(preset) if preset is not None else None
    wiring.check(profile, sensors, spec)
    out = wiring.derive(profile, sensors, spec)
    arguments = dict(out.odometry_arguments)
    if spec is not None and spec.params_argument in arguments:
        arguments[spec.params_argument] = package_file(arguments[spec.params_argument])
    options = replace(options, robot_params=robot_params)
    wired = replace(wired, odometry_arguments=tuple(arguments.items()))
    return options, wired, out, wiring.preset_nodes(preset) if preset else {}, notes


def method_preset(method) -> dict | None:
    """Return the preset a method descriptor names (None: it names none, or the share lacks it)."""
    if method is None or not method.preset:
        return None
    path = share(method.package, *method.preset.split('/'))
    return bringup.load_params(path) if os.path.isfile(path) else None


def package_file(value: str) -> str:
    """Return '<package>/<path>' as a file of the package's share, or an absolute path."""
    path = value if os.path.isabs(value) else share(*value.split('/', 1))
    if not os.path.isfile(path):
        raise bringup.BringupError(f'robot.odometry.params_file: {path} does not exist')
    return path


def _options(arg, robot_params: str, sim: bool, method: str | None = None) -> stack.Options:
    """Return the validated arguments (method: the robot file's; robot_ns, params_file: later)."""
    return stack.Options(
        robot_params=robot_params,
        params_file='',
        stack_ns=bringup.resolve_stack_ns(arg('stack_ns')),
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
    hidden = [UnsetLaunchConfiguration(name) for name in (*ARGUMENTS, *SIM_ONLY, folder.CONFIG)]
    return group([*hidden, *actions], scoped=True, forwarding=False)


def include_action(include: stack.Include, namespace: str = '', remaps=()) -> GroupAction:
    """Return a package launch in its own scope, under namespace ('': the root), with remaps."""
    # Only its explicit arguments reach it; its nodes find the namespace in ros_namespace
    # (dharma_utils.ros.launch.node_namespace), which the scope drops again after the include.
    path = share(include.package, 'launch', include.launch_file)
    source = PythonLaunchDescriptionSource(path)
    launch = IncludeLaunchDescription(source, launch_arguments=include.arguments.items())
    pushed = [PushRosNamespace(namespace)] if namespace else []
    return isolated([*pushed, *(SetRemap(a, b) for a, b in remaps), launch])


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
