"""The robot description every package reads: body, limits, frames, sensors, odometry, driver."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
import re

import numpy as np

from dharma_utils.config import derived, entries, nested, param
from dharma_utils.robot.body import Body

KINEMATICS = ('omni', 'diff')
ODOMETRY_MODES = ('bridge', 'tf', 'topic')
CMD_VEL_TYPES = ('twist', 'twist_stamped')
SENSOR_NAME = re.compile(r'^[a-z][a-z0-9_]*$')
YAML_WORDS = frozenset(('on', 'off', 'yes', 'no', 'y', 'n', 'true', 'false'))
MEASURED = (
    'base_height',
    'footprint.front',
    'footprint.rear',
    'footprint.half_width',
    'limits.max_vx',
    'limits.max_vy',
    'limits.max_wz',
    'limits.max_accel',
    'limits.max_decel',
    'limits.max_yaw_accel',
    'limits.reaction_time',
)
"""Fields a node that moves the robot needs measured: their defaults are placeholders."""


def fixed(default, **spec):
    """Declare a profile field: read at start, read-only afterwards (one model in every node)."""
    return param(default, live=False, **spec)


@dataclass(frozen=True)
class Footprint:
    """Rectangular footprint around base_link (x forward, y left)."""

    front: float = fixed(0.40, min=0.01, max=5.0, unit='m', doc='base_link to the front edge')
    rear: float = fixed(0.40, min=0.01, max=5.0, unit='m', doc='base_link to the rear edge')
    half_width: float = fixed(0.28, min=0.01, max=5.0, unit='m', doc='half of the body width')
    # the parts of robot.body in xy (x_min x_max y_min y_max each, base_link), set by
    # RobotProfile: every motion check keeps them clear too
    parts: tuple[float, ...] = derived(())

    @property
    def inscribed_radius(self) -> float:
        """Largest circle around base_link inside the footprint."""
        return min(self.front, self.rear, self.half_width)

    @property
    def circumscribed_radius(self) -> float:
        """Smallest circle around base_link containing the footprint (swept when turning)."""
        return math.hypot(max(self.front, self.rear), self.half_width)

    def boxes(self) -> list[tuple[np.ndarray, Footprint]]:
        """Return every part as (centre, footprint centred on it) for the motion checks."""
        v = self.parts
        out = []
        for x0, x1, y0, y1 in (v[i : i + 4] for i in range(0, len(v) - len(v) % 4, 4)):
            hx, hy = 0.5 * (x1 - x0), 0.5 * (y1 - y0)
            out.append((np.array([x0 + hx, y0 + hy]), Footprint(hx, hx, hy)))
        return out

    @property
    def reach_radius(self) -> float:
        """Smallest circle around base_link containing the footprint and its parts."""
        radii = [
            math.hypot(abs(c[0]) + b.front, abs(c[1]) + b.half_width) for c, b in self.boxes()
        ]
        return max([self.circumscribed_radius, *radii])

    def corners(self) -> np.ndarray:
        """Return the four corners (front-left first, counter-clockwise)."""
        f, r, w = self.front, self.rear, self.half_width
        return np.array([[f, w], [-r, w], [-r, -w], [f, -w]])

    def contains(self, points: np.ndarray, margin: float = 0.0) -> np.ndarray:
        """Return a mask of (N, 2) points inside the footprint grown by margin."""
        p = np.asarray(points, dtype=float).reshape(-1, 2)
        return (
            (p[:, 0] <= self.front + margin)
            & (p[:, 0] >= -self.rear - margin)
            & (np.abs(p[:, 1]) <= self.half_width + margin)
        )

    def grown(self, front: float, rear: float, side: float) -> Footprint:
        """Return the footprint grown by front, rear and side (m) on those edges."""
        return replace(
            self,
            front=self.front + front,
            rear=self.rear + rear,
            half_width=self.half_width + side,
        )

    def enclosing(self, body: Body) -> Footprint:
        """Return the smallest footprint box holding this one and every part of body (xy)."""
        parts = body.parts()
        if not len(parts):
            return self
        front = max(self.front, float(parts[:, 1].max()))
        rear = max(self.rear, float(-parts[:, 0].min()))
        side = max(self.half_width, float(np.abs(parts[:, 2:4]).max()))
        return replace(self, front=front, rear=rear, half_width=side)


@dataclass(frozen=True)
class Limits:
    """Motion limits and the braking model shared by every safety check."""

    max_vx: float = fixed(0.8, min=0.0, max=10.0, unit='m/s', doc='forward / backward speed')
    max_vy: float = fixed(0.4, min=0.0, max=10.0, unit='m/s', doc='sideways speed (omni only)')
    max_wz: float = fixed(1.0, min=0.0, max=10.0, unit='rad/s', doc='yaw rate')
    max_accel: float = fixed(0.5, min=0.01, max=20.0, unit='m/s^2', doc='linear acceleration')
    max_decel: float = fixed(0.6, min=0.05, max=20.0, unit='m/s^2', doc='braking deceleration')
    max_yaw_accel: float = fixed(1.5, min=0.05, max=50.0, unit='rad/s^2', doc='yaw braking')
    reaction_time: float = fixed(
        0.25, min=0.0, max=2.0, unit='s', doc='command to braking delay (sensing + transport)'
    )
    turn_drift: float = fixed(
        0.0, min=0.0, max=0.5, unit='m', doc='how far the body wanders turning in place (legs)'
    )
    turn_front_clearance: float = fixed(
        0.0, min=0.0, max=0.5, unit='m', doc='gap kept ahead of the front edge by every turn'
    )
    turn_forward_left: float = fixed(
        0.0, min=0.0, max=0.5, unit='m/s', doc='forward creep while turning left in place'
    )
    turn_forward_right: float = fixed(
        0.0, min=0.0, max=0.5, unit='m/s', doc='forward creep while turning right in place'
    )
    turn_lateral_left: float = fixed(
        0.0, min=-0.3, max=0.3, unit='m/s', doc='sideways creep (+: left) turning left in place'
    )
    turn_lateral_right: float = fixed(
        0.0, min=-0.3, max=0.3, unit='m/s', doc='sideways creep (+: left) turning right in place'
    )
    turn_settle_time: float = fixed(
        0.0, min=0.0, max=3.0, unit='s', doc='the forward creep goes on this long after a turn'
    )

    def turn_creep(self, direction: float) -> tuple[float, float]:
        """Return the (forward, left) creep (m/s) of a turn in place toward sign(direction)."""
        if direction >= 0.0:
            return self.turn_forward_left, self.turn_lateral_left
        return self.turn_forward_right, self.turn_lateral_right


@dataclass(frozen=True)
class Frames:
    """TF frame names (REP-105)."""

    map: str = fixed('map', doc='global, fixed frame')
    odom: str = fixed('odom', doc='continuous odometry frame')
    base: str = fixed('base_link', doc='robot body frame')


def name_problems(field: str, names: tuple[str, ...]) -> list[str]:
    """Return the sensor names that are invalid or repeated, under field."""
    bad = [n for n in names if not SENSOR_NAME.match(n) or n in YAML_WORDS]
    out = [f'{field}: invalid name {n!r} (^[a-z][a-z0-9_]*$, no YAML boolean word)' for n in bad]
    repeated = sorted({n for n in names if names.count(n) > 1})
    if repeated:
        out.append(f'{field}: repeated {repeated}')
    return out


@dataclass(frozen=True)
class SensorNames:
    """The described sensors by name, in order; each has a section robot.sensors.<kind>.<name>."""

    lidars: tuple[str, ...] = fixed((), doc='LiDAR names; the first is the default one')
    imus: tuple[str, ...] = fixed((), doc='IMU names')

    def validate(self) -> list[str]:
        """Return invalid or repeated names."""
        return name_problems('lidars', self.lidars) + name_problems('imus', self.imus)


@dataclass(frozen=True)
class OdometrySource:
    """Where odometry comes from: the estimator the bringup starts and how it reaches the stack."""

    method: str = fixed('', doc='estimator preset the bringup starts; empty: none')
    params_file: str = fixed(
        '', doc="estimator file, '<package>/<path>' or absolute; empty: preset"
    )
    lidars: tuple[str, ...] = fixed((), doc='LiDAR names the estimator reads; first is primary')
    imu: str = fixed('', doc='IMU name the estimator reads; empty: no IMU')
    mode: str = fixed('bridge', choices=ODOMETRY_MODES, doc='how odometry reaches localization')
    topic: str = fixed('', doc="nav_msgs/Odometry of the source; empty: the driver's")
    rate_hz: float = fixed(0.0, min=0.0, max=1000.0, unit='Hz', doc='nominal rate; 0: not watched')
    watch: bool = fixed(
        True, doc='false: run unwatched, robot.launch.py takes topic, rate, frames empty'
    )
    world_frame: str = fixed('', doc="bridge: the estimator's own world frame")
    body_frame: str = fixed('', doc="bridge: the estimator's own body frame")
    urdf_frame: str = fixed('', doc='URDF frame equal to the estimator body; empty: frame of imu')
    cloud_topic: str = fixed(
        '', doc='PointCloud2 for mapping and scan matching; empty: first lidar'
    )


@dataclass(frozen=True)
class Driver:
    """The robot driver's interface: its namespace and topics."""

    namespace: str = fixed('robot', doc='namespace of the driver topics; may be empty')
    cmd_vel_topic: str = fixed('cmd_vel', doc='velocity command; relative: under the namespace')
    odom_topic: str = fixed('odom', doc='driver odometry; empty: none')
    battery_topic: str = fixed('battery', doc='sensor_msgs/BatteryState; empty: none')
    cmd_vel_type: str = fixed('twist', choices=CMD_VEL_TYPES, doc='message type of commands')

    @staticmethod
    def resolve(namespace: str, topic: str) -> str:
        """Return topic as an absolute name: relative ones under namespace, empty stays empty."""
        if not topic or topic.startswith('/'):
            return topic
        ns = namespace.strip('/')
        return f'/{ns}/{topic}' if ns else f'/{topic}'

    def topic(self, name: str) -> str:
        """Return the absolute name of cmd_vel, odom or battery."""
        return self.resolve(self.namespace, getattr(self, f'{name}_topic'))


@dataclass(frozen=True)
class RobotProfile:
    """One description of the robot, shared by every node through the robot.* parameters."""

    name: str = fixed('robot', doc='robot model, for logs')
    kinematics: str = fixed('omni', choices=KINEMATICS, doc='omni: vx, vy, wz; diff: vx, wz')
    base_height: float = fixed(
        0.35, min=0.01, max=3.0, unit='m', doc='base_link above the floor when standing'
    )
    footprint: Footprint = nested(Footprint)
    body: Body = nested(Body)
    limits: Limits = nested(Limits)
    frames: Frames = nested(Frames)
    sensors: SensorNames = nested(SensorNames)
    odometry: OdometrySource = nested(OdometrySource)
    driver: Driver = nested(Driver)

    def __post_init__(self):
        # robot.body is the one description of the parts: the motion checks read them in xy
        parts = self.body.xy()
        if self.footprint.parts != parts:
            object.__setattr__(self, 'footprint', replace(self.footprint, parts=parts))

    @property
    def given(self) -> frozenset[str] | None:
        """Dotted field names the robot parameters set; None when the origin is unknown."""
        return self.__dict__.get('_given')

    def with_given(self, names) -> RobotProfile:
        """Return an equal profile that records the dotted field names its parameters set."""
        copy = replace(self)  # a new instance; the frozen sections are shared
        object.__setattr__(copy, '_given', frozenset(names))
        return copy

    def placeholders(self) -> tuple[str, ...]:
        """Return the dotted field names left at their default (every one when not known)."""
        given = self.given or frozenset()
        return tuple(e.name for e in entries(RobotProfile) if e.name not in given)

    @property
    def reach(self) -> Footprint:
        """Return the collision box: the footprint grown to hold every part of robot.body."""
        return self.footprint.enclosing(self.body)

    @property
    def can_strafe(self) -> bool:
        """True when the robot moves sideways."""
        return self.kinematics == 'omni'

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        problems = [f'body.{p}' for p in self.body.validate()]
        if not self.can_strafe and self.limits.max_vy > 0.0:
            problems.append('limits.max_vy must be 0 for diff kinematics')
        if len({self.frames.map, self.frames.odom, self.frames.base}) < 3:
            problems.append('frames.map, frames.odom and frames.base must differ')
        unknown = [n for n in self.odometry.lidars if n not in self.sensors.lidars]
        if unknown:
            problems.append(f'odometry.lidars: {unknown} not in sensors.lidars')
        if self.odometry.imu and self.odometry.imu not in self.sensors.imus:
            problems.append(f'odometry.imu: {self.odometry.imu!r} not in sensors.imus')
        return problems


def require_measured(profile: RobotProfile) -> list[str]:
    """Return the robot.* names of the MEASURED fields the parameters did not set."""
    placeholders = set(profile.placeholders())
    return [f'robot.{name}' for name in MEASURED if name in placeholders]
