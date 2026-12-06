"""The composition of the Dharma stack: which package launch files start, with which arguments."""

from __future__ import annotations

from dataclasses import dataclass, field

HEALTH_NODE = 'health_monitor_node'
ROUTE_NODE = 'path_loader_node'  # loads taught routes from sites_dir
# Health watches the driver's battery: below 0.5 Hz (or never) is a warning; 0: no stamp check.
BATTERY_HEALTH = '0.5:0'
# Navigation always subscribes battery and odom: a driver without one gets a hidden topic nobody
# publishes ('/_none/<name>'), since an empty argument falls back to '<name>' in the root.
NO_TOPIC = '/_none/{}'


@dataclass(frozen=True)
class Include:
    """One package launch file with its arguments and the remappings of its nodes."""

    package: str
    launch_file: str
    arguments: dict = field(default_factory=dict)
    remappings: tuple = ()


@dataclass(frozen=True)
class Options:
    """The resolved bringup arguments."""

    robot_params: str
    params_file: str
    robot_ns: str = 'robot'  # the driver namespace; empty: none
    cmd_vel_topic: str = '/robot/cmd_vel'  # the driver topics, absolute; empty: none
    odom_topic: str = '/robot/odom'
    battery_topic: str = '/robot/battery'
    odometry: str = 'fast_lio'
    use_sim_time: str = ''
    log_level: str = 'info'
    site: str = ''
    sites_dir: str = ''
    start_mapping: bool = False
    fiducials: bool = True
    fiducials_detector: str = 'apriltag'  # apriltag | aruco
    camera_image: str = ''
    camera_info: str = ''
    health: bool = True
    odometry_arguments: tuple = ()  # (name, value) pairs derived from the robot file


# component -> (package, launch file, nodes it starts, by node name)
COMPONENTS = {
    'odometry': ('dharma_odometry', 'odometry.launch.py', ('odometry_monitor_node',)),
    'localization': ('dharma_localization', 'localization.launch.py', ('localization_node',)),
    'perception': ('dharma_perception', 'perception.launch.py', ('lidar_sector_node',)),
    'mapping': (
        'dharma_mapping',
        'mapping.launch.py',
        ('grid_mapper_node', 'site_manager_node', 'route_recorder_node'),
    ),
    'navigation': (
        'dharma_navigation',
        'navigation.launch.py',
        (
            'planner_node',
            'path_loader_node',
            'path_follower_node',
            'obstacle_avoidance_node',
            'docking_node',
        ),
    ),
    'control': ('dharma_control', 'control.launch.py', ('control_mux_node',)),
    'health': ('dharma_health', 'health.launch.py', (HEALTH_NODE,)),
}
ESTIMATOR_NODES = {'fast_lio': ('fastlio_mapping_node',)}  # leg_kilo names its own node
FIDUCIAL_NODES = ('apriltag_throttle', 'apriltag')
DETECTOR_NODES = {'apriltag': 'apriltag', 'aruco': 'aruco_detector_node'}
SIM = ('dharma_sim', 'sim.launch.py', ('sim_robot_node',))
PARAMETER_ONLY = ('odometry_gate',)  # reads the files, then exits (wait_still)


def non_empty(arguments: dict) -> dict:
    """Return the arguments that are set (an empty one must never override a file)."""
    return {k: str(v) for k, v in arguments.items() if v is not None and str(v).strip()}


def flag(value: bool) -> str:
    """Return a launch bool."""
    return 'true' if value else 'false'


def common(o: Options) -> dict:
    """Return the arguments every package launch accepts (DESIGN.md section 7)."""
    return {
        'params_file': o.params_file,
        'robot_params': o.robot_params,
        'use_sim_time': o.use_sim_time,
        'log_level': o.log_level,
    }


def component_arguments(o: Options) -> dict:
    """Return the launch arguments of every component (before dropping empty ones)."""
    return {
        'odometry': {
            'method': o.odometry,
            'save_map': flag(o.start_mapping),
            'leg_odom_topic': o.odom_topic,
            'site_config': o.params_file,  # the estimator reads it too (FAST-LIO overrides)
            **dict(o.odometry_arguments),
        },
        'localization': {'sites_dir': o.sites_dir},
        'perception': {
            'fiducials': flag(o.fiducials),
            'fiducials_detector': o.fiducials_detector,
            'camera_image': o.camera_image,
            'camera_info': o.camera_info,
        },
        'mapping': {
            'sites_dir': o.sites_dir,
            'site': o.site,
            'start_mapping': 'true' if o.start_mapping else '',
        },
        'navigation': {
            'battery_topic': o.battery_topic or NO_TOPIC.format('battery'),
            'odom_topic': o.odom_topic or NO_TOPIC.format('odom'),
        },
        'control': {'cmd_vel_topic': o.cmd_vel_topic},  # the mux drives the robot
        'health': {},
    }


def battery_health(o: Options) -> str:
    """Return the health monitor's `sensors.topics` entry for the driver's battery ('': none)."""
    return f'{o.battery_topic}:{BATTERY_HEALTH}' if o.battery_topic else ''


def components(o: Options) -> list[str]:
    """Return the components to start, in launch order."""
    return [name for name in COMPONENTS if name != 'health' or o.health]


def compose(o: Options) -> list[Include]:
    """Return the package launch files of the stack with their arguments."""
    arguments = component_arguments(o)
    out = []
    for name in components(o):
        package, launch_file, _ = COMPONENTS[name]
        args = non_empty({**common(o), **arguments[name]})
        out.append(Include(package, launch_file, args))
    return out


def sim_include(o: Options, world: str = '', scenario: str = '', rviz: bool = False) -> Include:
    """Return the simulated robot (driver, LiDAR, IMU and odometry in one node)."""
    package, launch_file, _ = SIM
    args = {
        **common(o),
        'world': world,
        'scenario': scenario,
        'robot_ns': o.robot_ns,
        'site': o.site,
        'sites_dir': o.sites_dir,
        'rviz': flag(rviz),
    }
    return Include(package, launch_file, non_empty(args))


def node_names(o: Options, sim: bool = False) -> list[str]:
    """Return the fully qualified names of every node the bringup starts."""
    names = [n for c in components(o) for n in COMPONENTS[c][2]]
    names += ESTIMATOR_NODES.get(o.odometry, ())
    if o.fiducials:
        names += (FIDUCIAL_NODES[0], DETECTOR_NODES[o.fiducials_detector])
    if sim:
        names += SIM[2]
    return sorted(f'/{n}' for n in names)


def known_sections() -> list[str]:
    """Return every node name a parameter file of the bringup may configure."""
    names = [n for c in COMPONENTS.values() for n in c[2]]
    names += [n for nodes in ESTIMATOR_NODES.values() for n in nodes]
    return sorted({*names, *FIDUCIAL_NODES, *DETECTOR_NODES.values(), *SIM[2], *PARAMETER_ONLY})
