"""Per-sensor sections of the robot description: robot.sensors.lidar.<name>. and .imu.<name>."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.config import ConfigError, build, entries
from dharma_utils.robot.profile import RobotProfile, SensorNames, fixed

LIDAR_SECTION = 'sensors.lidar.'
IMU_SECTION = 'sensors.imu.'


@dataclass(frozen=True)
class Lidar:
    """One LiDAR as its driver publishes it."""

    topic: str = fixed('', doc='cloud topic, as the driver publishes it (required)')
    type: str = fixed('pointcloud2', doc='input adapter name')
    frame: str = fixed('', doc='TF frame of the points (required)')
    frame_policy: str = fixed(
        'check', choices=('check', 'override'), doc='check: another header frame is rejected'
    )
    rate_hz: float = fixed(10.0, min=0.1, max=1000.0, unit='Hz', doc='nominal scan rate')
    stamp: str = fixed(
        'header', choices=('header', 'arrival'), doc='arrival: sensor clock not synchronised'
    )
    required: bool = fixed(True, doc='not usable: every sector BLOCKED; false: never blocks')
    lowest_beam_deg: float = fixed(
        0.0, min=-90.0, max=0.0, unit='deg', doc='lowest beam in the sensor frame'
    )

    def validate(self) -> list[str]:
        """Return the required fields that are empty."""
        return [f'{name}: required' for name in ('topic', 'frame') if not getattr(self, name)]


@dataclass(frozen=True)
class Imu:
    """One IMU as its driver publishes it."""

    topic: str = fixed('', doc='sensor_msgs/Imu topic (required)')
    frame: str = fixed('', doc='TF frame of the IMU; set: wins over the header')
    rate_hz: float = fixed(
        0.0, min=0.0, max=10000.0, unit='Hz', doc='nominal rate; 0: not watched'
    )

    def validate(self) -> list[str]:
        """Return the required fields that are empty."""
        return [] if self.topic else ['topic: required']


@dataclass(frozen=True)
class Sensors:
    """Every described sensor, in the order of robot.sensors.lidars and robot.sensors.imus."""

    lidars: tuple[tuple[str, Lidar], ...] = ()
    imus: tuple[tuple[str, Imu], ...] = ()

    def lidar(self, name: str) -> Lidar:
        """Return the LiDAR called name; raise KeyError."""
        return dict(self.lidars)[name]

    def imu(self, name: str) -> Imu:
        """Return the IMU called name; raise KeyError."""
        return dict(self.imus)[name]


def lidar_prefix(name: str, prefix: str = 'robot.') -> str:
    """Return the parameter prefix of the LiDAR called name."""
    return f'{prefix}{LIDAR_SECTION}{name}.'


def imu_prefix(name: str, prefix: str = 'robot.') -> str:
    """Return the parameter prefix of the IMU called name."""
    return f'{prefix}{IMU_SECTION}{name}.'


def _listed(values: dict, key: str) -> list[str]:
    raw = values.get(key) or ()
    return [] if isinstance(raw, str) else [n for n in raw if n != '']


def known_names(values: dict, prefix: str = 'robot.') -> set[str]:
    """Return every valid robot.* name: the profile and the sections of the listed sensors."""
    names = {e.name for e in entries(RobotProfile, prefix)}
    for name in _listed(values, f'{prefix}sensors.lidars'):
        names |= {e.name for e in entries(Lidar, lidar_prefix(name, prefix))}
    for name in _listed(values, f'{prefix}sensors.imus'):
        names |= {e.name for e in entries(Imu, imu_prefix(name, prefix))}
    return names


def read(values: dict, prefix: str = 'robot.') -> Sensors:
    """Build every listed sensor; raise ConfigError for unlisted sections and unknown fields."""
    listed = build(SensorNames, values, f'{prefix}sensors.')
    problems, lidars, imus = [], [], []
    for cls, names, make_prefix, out in (
        (Lidar, listed.lidars, lidar_prefix, lidars),
        (Imu, listed.imus, imu_prefix, imus),
    ):
        for name in names:
            try:
                out.append((name, build(cls, values, make_prefix(name, prefix))))
            except ConfigError as error:
                problems += error.problems
    known = known_names(values, prefix)
    sections = (f'{prefix}{LIDAR_SECTION}', f'{prefix}{IMU_SECTION}')
    problems += [
        f'{key}: not a field of a listed sensor ({prefix}sensors.lidars, {prefix}sensors.imus)'
        for key in sorted(values)
        if key.startswith(sections) and key not in known
    ]
    if problems:
        raise ConfigError(problems)
    return Sensors(tuple(lidars), tuple(imus))
