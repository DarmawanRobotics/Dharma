"""The composition of the Dharma stack: which package launch files start, with which arguments."""

from __future__ import annotations

from dataclasses import dataclass, field

from dharma_odometry import methods as odometry_methods
from dharma_utils.config import param

HEALTH_NODE = 'health_monitor_node'
DOCKING_NODE = 'docking_node'  # navigation starts it only with docking:=true
# Health watches the driver's battery: below 0.5 Hz (or never) is a warning; 0: no stamp check.
BATTERY_HEALTH = '0.5:0'
# fiducials_detector -> the nodes of fiducials:=true; first: the stack's own detector
FIDUCIAL_NODES = {
    'aruco': ('apriltag_throttle', 'aruco_detector_node'),
    'apriltag': ('apriltag_throttle', 'apriltag'),  # apriltag_ros
}
DETECTORS = tuple(FIDUCIAL_NODES)
# Navigation always subscribes battery and odom: a driver without one gets a hidden topic nobody
# publishes ('/_none/<name>'), since an empty argument falls back to '<name>' in the root.
NO_TOPIC = '/_none/{}'


@dataclass(frozen=True)
class Include:
    """One package launch file with its arguments."""

    package: str
    launch_file: str
    arguments: dict = field(default_factory=dict)


@dataclass(frozen=True)
class Options:
    """The bringup arguments: each field is a launch argument, its default the launch default."""

    robot_params: str = param(
        '',
        doc='robot profile (robot.* parameters); empty: config/robot.yaml, '
        "on the simulator dharma_sim's simulated robot",
    )
    params_file: str = param('', doc='parameters on top of config/stack.yaml; empty: none')
    use_sim_time: str = param('', doc='true | false; empty: from the parameter files')
    log_level: str = param('info', doc='debug, info, warn, error')
    robot_ns: str = param(
        '', doc='driver namespace; empty: robot.driver.namespace of the robot file'
    )
    stack_ns: str = param(
        '', doc='namespace of every stack node and the simulator (not the driver); empty: the root'
    )
    robot_driver: str = param('', doc='<package>[/<file>.launch.py]; empty: started elsewhere')
    odometry: str = param(
        '', doc='registered method (fast_lio, external, ...); empty: robot.odometry.method'
    )
    site: str = param('', doc='site to load (or to map); empty: from the files or the last one')
    sites_dir: str = param('', doc='sites directory; empty: from the parameter files')
    start_mapping: bool = param(False, doc='true: map `site` from the start when it is new')
    fiducials: bool = param(False, doc='camera throttle + tag detector; the product turns it on')
    fiducials_detector: str = param(
        'aruco',
        doc='tag detector: dharma_perception (site/tags) or apriltag_ros',
        choices=DETECTORS,
    )
    camera_image: str = param('', doc='camera image topic; empty: the perception default')
    camera_info: str = param('', doc='camera info topic; empty: the perception default')
    health: bool = param(True, doc='start the health monitor')
    docking: bool = param(False, doc='start docking_node (navigation); the product turns it on')


@dataclass(frozen=True)
class Wired:
    """What the robot file decides for the includes: the driver topics, the estimator arguments."""

    cmd_vel_topic: str = '/robot/cmd_vel'  # absolute; the defaults of dharma_utils.robot.Driver
    odom_topic: str = '/robot/odom'  # empty: the driver has none
    battery_topic: str = '/robot/battery'  # empty: the driver has none
    odometry_arguments: tuple = ()  # (name, value) pairs for odometry.launch.py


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
            DOCKING_NODE,
        ),
    ),
    'control': ('dharma_control', 'control.launch.py', ('control_mux_node',)),
    'health': ('dharma_health', 'health.launch.py', (HEALTH_NODE,)),
}
SIM = ('dharma_sim', 'sim.launch.py', ('sim_robot_node',))
# The robot's topics in dharma_rviz's (relative) layout: under stack_ns, RViz reads them at the
# root, where they are without stack_ns; its stack topics follow RViz into stack_ns
RVIZ_ROBOT_TOPICS = ('robot_description', 'camera/camera/color/image_raw')
PARAMETER_ONLY = ('odometry_gate',)  # reads the files, then exits (wait_still)
# Started on its own, not by this bringup, with the robot folder's stack.yaml as params_file
# (its robot_commands live there): a section for it is no typo.
SEPARATE = ('dharma_bridge', 'bridge.launch.py', ('bridge_node',))


def estimator_nodes() -> dict:
    """Return method -> the estimator nodes it starts, from dharma_odometry's method registry."""
    found = odometry_methods.discover().items()
    return {name: (m.estimator.node,) for name, m in found if m.estimator is not None}


def non_empty(arguments: dict) -> dict:
    """Return the arguments that are set (an empty one must never override a file)."""
    return {k: str(v) for k, v in arguments.items() if v is not None and str(v).strip()}


def flag(value: bool) -> str:
    """Return a launch bool."""
    return 'true' if value else 'false'


def common(o: Options) -> dict:
    """Return the arguments every package launch accepts."""
    return {
        'params_file': o.params_file,
        'robot_params': o.robot_params,
        'use_sim_time': o.use_sim_time,
        'log_level': o.log_level,
    }


def component_arguments(o: Options, w: Wired) -> dict:
    """Return the launch arguments of every component (before dropping empty ones)."""
    return {
        'odometry': {
            'method': o.odometry,
            'save_map': flag(o.start_mapping),
            'leg_odom_topic': w.odom_topic,
            'site_config': o.params_file,  # the estimator reads it too (FAST-LIO overrides)
            **dict(w.odometry_arguments),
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
            'battery_topic': w.battery_topic or NO_TOPIC.format('battery'),
            'odom_topic': w.odom_topic or NO_TOPIC.format('odom'),
            'sites_dir': o.sites_dir,
            'docking': flag(o.docking),
        },
        'control': {'cmd_vel_topic': w.cmd_vel_topic},  # the mux drives the robot
        'health': {},
    }


def battery_health(w: Wired) -> str:
    """Return the health monitor's `sensors.topics` entry for the driver's battery ('': none)."""
    return f'{w.battery_topic}:{BATTERY_HEALTH}' if w.battery_topic else ''


def components(o: Options) -> list[str]:
    """Return the components to start, in launch order."""
    return [name for name in COMPONENTS if name != 'health' or o.health]


def compose(o: Options, w: Wired | None = None) -> list[Include]:
    """Return the package launch files of the stack with their arguments (w None: Wired())."""
    arguments = component_arguments(o, w or Wired())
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


def sim_remaps(stack_ns: str, outputs: tuple = ()) -> tuple:
    """Return the simulator's remaps under stack_ns: its outputs and RViz's robot topics at /."""
    # outputs: the simulator's estimator and IMU topics (launch.sim_outputs)
    # Remaps of the include, not Include arguments: they hold under stack_ns only
    if not stack_ns:
        return ()
    topics = (*outputs, *RVIZ_ROBOT_TOPICS)
    return tuple((t, f'/{t}') for t in topics if t and not t.startswith('/'))


# Health of the simulated estimator: the cloud (10 Hz) and the odometry (20 Hz) below these
# rates are a warning that slows the robot down to SIM_HEALTH_SCALE, as a late TF does.
SIM_HEALTH_CLOUD_HZ = 5.0
SIM_HEALTH_ODOMETRY_HZ = 8.0
SIM_HEALTH_SCALE = 0.5


def sim_health(found) -> dict:
    """Return the health topics and rules that watch the simulator's cloud and odometry."""
    # The topics stay as the simulator names them; under stack_ns sim_sensor_topics moves them
    # to the root. A rule matches the resolved name (sensor:/<ns>/<topic>): '*/' for any ns.
    watched = ((found.cloud_topic, SIM_HEALTH_CLOUD_HZ), (found.lio_topic, SIM_HEALTH_ODOMETRY_HZ))
    rules = [f'sensor:*/{topic.lstrip("/")}={SIM_HEALTH_SCALE}' for topic, _ in watched]
    return {
        'sensors': {'topics': [f'{topic}:{hz}' for topic, hz in watched]},
        'degradation': {'rules': [*rules, f'tf:*={SIM_HEALTH_SCALE}']},
    }


def sim_estimator_params(found) -> dict:
    """Return the stack's estimator names for the simulator's outputs (dharma_sim Interfaces)."""
    # The outputs are at the root, under stack_ns too (sim_remaps): the nodes read them there.
    cloud, odom, imu = (
        f'/{t.lstrip("/")}' for t in (found.cloud_topic, found.lio_topic, found.imu_topic)
    )
    sections = {
        'lidar_sector_node': {'input': {'pointcloud_topic': cloud}},
        'odometry_monitor_node': {'odom_topic': odom, 'imu_topic': imu},
        'localization_node': {
            'lio_odom_frame': found.world_frame,
            'lio_body_frame': found.body_frame,
            'imu_frame': found.imu_frame,
            'leveling': {'imu_topic': imu},
            'scan_match': {'cloud_topic': cloud},
        },
        'grid_mapper_node': {'cloud_topic': cloud},
        HEALTH_NODE: sim_health(found),
    }
    return {node: {'ros__parameters': values} for node, values in sections.items()}


def sim_sensor_topics(topics: list, outputs: tuple) -> list:
    """Return health sensors.topics with the simulator's outputs at the root, as under stack_ns."""
    # sim_remaps puts a relative output at /<name>, and an absolute one is there already.
    root = {t.lstrip('/'): f'/{t.lstrip("/")}' for t in outputs if t}
    out = []
    for entry in topics:
        topic, colon, rest = entry.partition(':')
        out.append(f'{root.get(topic, topic)}{colon}{rest}')
    return out


def node_names(o: Options, sim: bool = False) -> list[str]:
    """Return the fully qualified names of every node the bringup starts."""
    names = [n for c in components(o) for n in COMPONENTS[c][2]]
    names = [n for n in names if o.docking or n != DOCKING_NODE]
    names += estimator_nodes().get(o.odometry, ())
    if o.fiducials:
        names += FIDUCIAL_NODES[o.fiducials_detector]
    if sim:
        names += SIM[2]
    ns = f'/{o.stack_ns}' if o.stack_ns else ''
    return sorted(f'{ns}/{n}' for n in names)


def known_sections() -> list[str]:
    """Return every node name a parameter file of the bringup may configure."""
    names = [n for c in COMPONENTS.values() for n in c[2]]
    names += [n for nodes in estimator_nodes().values() for n in nodes]
    names += [n for nodes in FIDUCIAL_NODES.values() for n in nodes]
    return sorted({*names, *SIM[2], *SEPARATE[2], *PARAMETER_ONLY})
