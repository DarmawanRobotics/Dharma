"""A site's charging point: a map pose in <site>/charging_point.json, read tolerantly."""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
import json
import math

from dharma_utils.io import write_json_atomic

CHARGING_POINT_FILE = 'charging_point.json'
KEYS = ('x', 'y', 'yaw')
FRAME = 'map'


@dataclass(frozen=True)
class ChargingPoint:
    """Where docking turns to the dock and starts the robot's charging (m, m, rad; map)."""

    x: float
    y: float
    yaw: float

    def text(self) -> str:
        """Describe the point for a message."""
        return f'x {self.x:.3f} m, y {self.y:.3f} m, yaw {math.degrees(self.yaw):.1f} deg'


def charging_point(x, y, yaw) -> ChargingPoint | None:
    """Return the point of three finite numbers (yaw wrapped to +-pi), else None."""
    values = (x, y, yaw)
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in values):
        return None
    if not all(math.isfinite(v) for v in values):
        return None
    return ChargingPoint(float(x), float(y), math.remainder(float(yaw), 2.0 * math.pi))


def parse(data) -> tuple[ChargingPoint | None, str]:
    """Return (the point, '') of the file's object, or (None, why it is not one)."""
    if not isinstance(data, dict):
        return None, 'expected an object with x, y and yaw'
    missing = [k for k in KEYS if k not in data]
    if missing:
        return None, f'no {", ".join(missing)}'
    point = charging_point(*(data[k] for k in KEYS))
    if point is None:
        return None, 'x, y and yaw must be finite numbers (m, m, rad)'
    frame = data.get('frame', FRAME)
    if frame != FRAME:
        return None, f'frame {frame!r} is not {FRAME!r}'
    return point, ''


def read_charging_point(path: str) -> tuple[ChargingPoint | None, str]:
    """Return (the point or None, a problem); a missing file is no point and no problem."""
    try:
        with open(path, encoding='utf-8') as f:
            data = json.load(f)
    except FileNotFoundError:
        return None, ''
    except (OSError, ValueError) as error:
        return None, f'{CHARGING_POINT_FILE}: {error}'
    point, why = parse(data)
    return point, f'{CHARGING_POINT_FILE}: {why}' if why else ''


def write_charging_point(path: str, point: ChargingPoint, marked: datetime | None = None):
    """Write the point atomically (the previous file kept as .bak); OSError when it cannot."""
    stamp = (marked or datetime.now()).isoformat(timespec='seconds')
    data = {k: round(float(getattr(point, k)), 6) for k in KEYS}
    data.update(frame=FRAME, marked=stamp)
    write_json_atomic(path, data)
