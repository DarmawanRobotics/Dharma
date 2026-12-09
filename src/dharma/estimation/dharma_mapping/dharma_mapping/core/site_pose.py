"""A map pose kept in a site file (<site>/<name>.json): read tolerantly, written atomically."""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
import json
import math

from dharma_utils.io import write_json_atomic

KEYS = ('x', 'y', 'yaw')
FRAME = 'map'


@dataclass(frozen=True)
class SitePose:
    """A pose in the site's map frame (m, m, rad)."""

    x: float
    y: float
    yaw: float

    def text(self) -> str:
        """Describe the pose for a message."""
        return f'x {self.x:.3f} m, y {self.y:.3f} m, yaw {math.degrees(self.yaw):.1f} deg'


def site_pose(x, y, yaw) -> SitePose | None:
    """Return the pose of three finite numbers (yaw wrapped to +-pi), else None."""
    values = (x, y, yaw)
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in values):
        return None
    if not all(math.isfinite(v) for v in values):
        return None
    return SitePose(float(x), float(y), math.remainder(float(yaw), 2.0 * math.pi))


def parse(data) -> tuple[SitePose | None, str]:
    """Return (the pose, '') of the file's object, or (None, why it is not one)."""
    if not isinstance(data, dict):
        return None, 'expected an object with x, y and yaw'
    missing = [k for k in KEYS if k not in data]
    if missing:
        return None, f'no {", ".join(missing)}'
    pose = site_pose(*(data[k] for k in KEYS))
    if pose is None:
        return None, 'x, y and yaw must be finite numbers (m, m, rad)'
    frame = data.get('frame', FRAME)
    if frame != FRAME:
        return None, f'frame {frame!r} is not {FRAME!r}'
    return pose, ''


def read_site_pose(path: str, name: str) -> tuple[SitePose | None, str]:
    """Return (the pose or None, a problem prefixed with name); a missing file is no problem."""
    try:
        with open(path, encoding='utf-8') as f:
            data = json.load(f)
    except FileNotFoundError:
        return None, ''
    except (OSError, ValueError) as error:
        return None, f'{name}: {error}'
    pose, why = parse(data)
    return pose, f'{name}: {why}' if why else ''


def write_site_pose(path: str, pose: SitePose, marked: datetime | None = None):
    """Write the pose atomically (the previous file kept as .bak); OSError when it cannot."""
    stamp = (marked or datetime.now()).isoformat(timespec='seconds')
    data = {k: round(float(getattr(pose, k)), 6) for k in KEYS}
    data.update(frame=FRAME, marked=stamp)
    write_json_atomic(path, data)
