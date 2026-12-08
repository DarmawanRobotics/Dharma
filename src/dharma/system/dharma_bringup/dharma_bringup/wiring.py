"""Package parameters derived from the robot description and the estimator preset (no ROS)."""

from __future__ import annotations

from dataclasses import dataclass, field, fields

from dharma_bringup.bringup import BringupError
from dharma_bringup.params import WILDCARD, merge, nested, node_sections
from dharma_utils.config import dotted
from dharma_utils.robot import RobotProfile, Sensors

PRESET_SECTION = 'preset'  # read by the bringup only
HEALTH_LIDAR_SHARE = 0.5  # a LiDAR below half its rate is a health warning
HEALTH_ODOMETRY_SHARE = 0.8
DEGRADED_SCALE = 0.5  # speed scale while a watched input is degraded
# The input types of dharma_perception's lidar_sector_node: the one LiDAR the stack reads.
LIDAR_TYPES = ('pointcloud2', 'livox_custom', 'laserscan')
# lidar_sector_node republishes every cloud it reads, thinned, with the cloud's header: health
# reads the LiDAR's rate and stamps there, so only perception takes the whole cloud.
LIDAR_RELAY = 'perception/cloud_preview'


@dataclass(frozen=True)
class Preset:
    """What the bringup needs to know about an estimator (dharma_odometry/config/presets)."""

    node: str
    lidar_param: str
    imu_param: str
    params_argument: str
    input_type: str
    lidars: int
    needs_imu: bool


@dataclass(frozen=True)
class Wiring:
    """The derived values: node parameters, health entries and odometry launch arguments."""

    params: dict = field(default_factory=dict)
    sensor_topics: list = field(default_factory=list)
    sensor_rules: list = field(default_factory=list)
    odometry_arguments: dict = field(default_factory=dict)
    tf_edges: list = field(default_factory=list)  # health tf.edges: 'parent->child'
    warnings: list = field(default_factory=list)  # what the description leaves unwatched
    sensor_relays: list = field(default_factory=list)  # health sensors.relays: 'topic=relay'


def unwatched_odometry(profile: RobotProfile) -> list[str]:
    """Return the robot.odometry fields left empty that health and localization need."""
    # topic (empty: the driver's odom) and rate_hz: health's rate and staleness rule; the frames:
    # localization's bridge.
    odometry = profile.odometry
    missing = [] if odometry.topic or profile.driver.topic('odom') else ['topic']
    if odometry.mode == 'bridge':
        missing += [n for n in ('world_frame', 'body_frame') if not getattr(odometry, n)]
    return missing + (['rate_hz'] if odometry.rate_hz <= 0.0 else [])


def check_watched(profile: RobotProfile, name: str, method) -> list[str]:
    """Raise BringupError unless the robot file writes what an estimator without a preset does."""
    # Returns the warnings of robot.odometry.watch: false, the robot file's explicit opt-out.
    missing = unwatched_odometry(profile)
    if not profile.odometry.watch:
        if not missing:
            return []
        health = (
            ', health reports odometry:unwatched' if {'topic', 'rate_hz'} & set(missing) else ''
        )
        return [
            f'robot.odometry.watch is false: the odometry runs with {", ".join(missing)} '
            f'empty{health}'
        ]
    if not missing:
        return []
    why = 'its estimator runs outside the stack'
    if method is None or method.estimator is not None:
        why = 'its method names no preset'
    raise BringupError(
        f'odometry {name}: {why}, so set robot.odometry.{", ".join(missing)} in the robot file '
        '(robot.odometry.watch: false runs with nothing watching the odometry)'
    )


def read_preset(data: dict) -> Preset:
    """Return the preset section of an estimator preset file; raise BringupError naming a gap."""
    values = data.get(PRESET_SECTION, {}).get('ros__parameters', {})
    names = [f.name for f in fields(Preset)]
    missing = [n for n in names if n not in values]
    if missing:
        raise BringupError(f'estimator preset: set {", ".join(missing)} under "{PRESET_SECTION}"')
    return Preset(**{n: values[n] for n in names})


def robot_with_preset(robot: dict, preset: dict) -> dict:
    """Return the robot file with the preset's '/**' values under it (the robot file wins)."""
    shared = {WILDCARD: preset.get(WILDCARD, {'ros__parameters': {}})}
    return merge(shared, {k: v for k, v in robot.items() if k == WILDCARD})


def under_robot(preset: dict | None, publishes: dict) -> dict | None:
    """Return what goes under the robot file: the preset, else what the method publishes."""
    if preset is not None or not publishes:
        return preset
    return {WILDCARD: {'ros__parameters': {'robot': {'odometry': dict(publishes)}}}}


def preset_nodes(preset: dict) -> dict:
    """Return the preset's node sections (below the stack file)."""
    return node_sections({k: v for k, v in preset.items() if k not in (PRESET_SECTION, WILDCARD)})


def check(profile: RobotProfile, sensors: Sensors, preset: Preset | None) -> None:
    """Raise BringupError where the description cannot be wired (or does not fit the preset)."""
    if preset is not None:
        check_preset(profile, sensors, preset)
    if not sensors.lidars:  # more than one: robot_description stops the launch first
        raise BringupError('robot.sensors.lidars lists no LiDAR: perception reads one LiDAR topic')
    name, lidar = sensors.lidars[0]
    if lidar.type not in LIDAR_TYPES:
        raise BringupError(
            f'robot.sensors.lidar.{name}.type is {lidar.type!r}: perception reads '
            f'{", ".join(LIDAR_TYPES)}'
        )


def check_preset(profile: RobotProfile, sensors: Sensors, preset: Preset) -> None:
    """Raise BringupError where the estimator inputs do not fit the preset."""
    odometry = profile.odometry
    if len(odometry.lidars) != preset.lidars:
        raise BringupError(
            f'robot.odometry.lidars names {len(odometry.lidars)}, the {preset.node} preset '
            f'reads {preset.lidars}'
        )
    if preset.needs_imu and not odometry.imu:
        raise BringupError(f'robot.odometry.imu is empty, the {preset.node} preset needs an IMU')
    kind = sensors.lidar(odometry.lidars[0]).type if odometry.lidars else preset.input_type
    if kind != preset.input_type and not odometry.params_file:
        raise BringupError(
            f'robot.sensors.lidar.{odometry.lidars[0]}.type is {kind}, the {preset.node} preset '
            f'is tuned for {preset.input_type}: set robot.odometry.params_file'
        )


def derive(profile: RobotProfile, sensors: Sensors, preset: Preset | None) -> Wiring:
    """Return the package parameters the description decides (check() first)."""
    params: dict = {}

    def put(node: str, name: str, value) -> None:
        params.setdefault(node, {}).setdefault('ros__parameters', {})[name] = value

    topics, rules, warnings = _health(profile, sensors)
    _, lidar = sensors.lidars[0]  # the one LiDAR (check)
    relays = [f'{lidar.topic}={LIDAR_RELAY}']
    arguments = _odometry(profile, sensors, preset, put)
    _localization(profile, sensors, put)
    put('lidar_sector_node', 'input.type', lidar.type)
    topic_name = 'livox_topic' if lidar.type == 'livox_custom' else 'pointcloud_topic'
    put('lidar_sector_node', f'input.{topic_name}', lidar.topic)
    put('lidar_sector_node', 'input.frame', lidar.frame)
    put('lidar_sector_node', 'memory.lower_fov_deg', lidar.lowest_beam_deg)
    if lidar.type == 'laserscan':  # one point per ray: perception refuses k 2
        put('lidar_sector_node', 'front.k', 1)
        put('lidar_sector_node', 'safety.k', 1)
    odometry = profile.odometry
    bridge = odometry.mode == 'bridge' and odometry.world_frame and odometry.body_frame
    edges = [f'{odometry.world_frame}->{odometry.body_frame}'] if bridge else []
    return Wiring(nest(params), topics, rules, arguments, edges, warnings, relays)


def _health(profile: RobotProfile, sensors: Sensors) -> tuple[list, list, list]:
    """Return the health topics, rules and warnings of the LiDAR and of the odometry source."""
    topics, rules, warnings = [], [], []
    for _, lidar in sensors.lidars:
        suffix = ':0' if lidar.stamp == 'arrival' else ''  # no stamp check: sensor clock
        topics.append(f'{lidar.topic}:{round(lidar.rate_hz * HEALTH_LIDAR_SHARE, 3)}{suffix}')
        rules.append(f'sensor:{lidar.topic}={DEGRADED_SCALE}')
    odometry = profile.odometry
    topic = odometry.topic or profile.driver.topic('odom')  # empty: the driver's odometry
    if not topic:
        warnings.append('health watches no odometry: set robot.odometry.topic and rate_hz')
    elif odometry.rate_hz <= 0.0:
        warnings.append(f'health does not watch {topic}: set robot.odometry.rate_hz')
    else:
        topics.append(f'{topic}:{round(odometry.rate_hz * HEALTH_ODOMETRY_SHARE, 3)}')
        rules.append(f'sensor:{topic}={DEGRADED_SCALE}')
    return topics, rules, warnings


def _odometry(profile: RobotProfile, sensors: Sensors, preset: Preset | None, put) -> dict:
    """Put the estimator, gate and monitor inputs; return the odometry launch arguments."""
    odometry = profile.odometry
    imu = sensors.imu(odometry.imu) if odometry.imu else None
    arguments = {}
    topic = odometry.topic or profile.driver.topic('odom')  # empty: the driver's odometry
    if topic:
        put('odometry_monitor_node', 'odom_topic', topic)
    put('odometry_monitor_node', 'imu_topic', imu.topic if imu else '')
    if imu is None:
        arguments['wait_still'] = 'false'
    else:
        put('odometry_gate', 'imu_topic', imu.topic)
    if preset is not None:
        if odometry.lidars:
            put(preset.node, preset.lidar_param, sensors.lidar(odometry.lidars[0]).topic)
        if imu is not None:
            put(preset.node, preset.imu_param, imu.topic)
        if odometry.params_file:
            arguments[preset.params_argument] = odometry.params_file
    return arguments


def _localization(profile: RobotProfile, sensors: Sensors, put) -> None:
    """Put the estimator frames, the leveling IMU and the cloud of localization and mapping."""
    odometry = profile.odometry
    imu = sensors.imu(odometry.imu) if odometry.imu else None
    if odometry.mode == 'bridge' and odometry.world_frame and odometry.body_frame:
        put('localization_node', 'lio_odom_frame', odometry.world_frame)
        put('localization_node', 'lio_body_frame', odometry.body_frame)
    body = odometry.urdf_frame or (imu.frame if imu else '')
    if body:
        put('localization_node', 'imu_frame', body)
    if imu is None:
        put('localization_node', 'leveling.enabled', False)
    else:
        put('localization_node', 'leveling.imu_topic', imu.topic)
    cloud = odometry.cloud_topic or next(
        (lidar.topic for _, lidar in sensors.lidars if lidar.type == 'pointcloud2'), ''
    )
    if cloud:
        put('localization_node', 'scan_match.cloud_topic', cloud)
        put('grid_mapper_node', 'cloud_topic', cloud)


def nest(params: dict) -> dict:
    """Return {node: {'ros__parameters': {'a.b': v}}} with dotted names as nested mappings."""
    return {node: {'ros__parameters': nested(s['ros__parameters'])} for node, s in params.items()}


def unite(product: list, derived: list, key) -> list:
    """Return the product's entries, then the derived ones whose key it does not list."""
    listed = {key(entry) for entry in product}
    return [*product, *(entry for entry in derived if key(entry) not in listed)]


def overridden(derived: dict, files: dict) -> list[str]:
    """Return 'node name' for every derived parameter a parameter file sets as well."""
    found = []
    files = node_sections(files)
    for node, section in derived.items():
        written = dotted(files.get(node, {}).get('ros__parameters', {}))
        found += [f'{node} {n}' for n in dotted(section['ros__parameters']) if n in written]
    return found


def topic_key(entry: str) -> str:
    """Return the topic of a health `sensors.topics` entry."""
    return entry.partition(':')[0]


def rule_key(entry: str) -> str:
    """Return the issue pattern of a health `degradation.rules` entry."""
    return entry.rpartition('=')[0]


def relay_key(entry: str) -> str:
    """Return the watched topic of a health `sensors.relays` entry."""
    return entry.partition('=')[0].strip()


def health_lists(product: dict, defaults: dict, out: Wiring) -> tuple[list, list, list]:
    """Return the health topics, rules and relays: the product's entries, then the derived."""
    # Unset lists: no topics (the description lists the sensors), and the package's rules
    # without its sensor rules (they name the package's example sensors).
    topics = [t for t in (product.get('topics') or []) if t]
    rules = product.get('rules')
    if rules is None:
        rules = [r for r in defaults.get('rules') or [] if not r.startswith('sensor:')]
    rules = [r for r in rules if r]
    relays = [r for r in (product.get('relays') or []) if r]  # '<topic>=<topic>': the topic
    return (
        unite(topics, out.sensor_topics, topic_key),
        unite(rules, out.sensor_rules, rule_key),
        unite(relays, out.sensor_relays, relay_key),
    )
