"""Tag files (map poses of fiducials) and the timer-driven session that records them."""

from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np

from dharma_utils.io import SiteTag, locked, read_site_tags, write_tag_poses
from dharma_utils.math import (
    circular_std,
    make_transform,
    quat_from_matrix,
    quat_normalize,
    rpy_from_quat,
    transform_parts,
    yaw_of,
)


def load_site_tags(path: str) -> tuple[dict[str, SiteTag], list[str]]:
    """Return ({frame: SiteTag}, problems) of a tags file; a missing or empty path is {}."""
    if not path:
        return {}, []
    return read_site_tags(path)


def surveyed(tags: dict[str, SiteTag]) -> dict[str, np.ndarray]:
    """Return {frame: 4x4 map->tag} of the tags that have a map pose."""
    return {f: make_transform(t.pose[:3], t.pose[3:]) for f, t in tags.items() if t.pose}


def merge_tags(
    path: str, new: dict[str, np.ndarray], held: dict[str, SiteTag]
) -> tuple[dict[str, SiteTag], str, list[str]]:
    """Write new poses of the tags the file still holds as held; return (tags, error, left out)."""
    # the other poses and every declaration stay
    try:
        with locked(path):  # the site manager rewrites the file under the same lock
            left = write_tag_poses(path, {f: pose_values(m) for f, m in new.items()}, held)
    except ValueError as error:
        return {}, f'tags file left untouched, fix it first: {error}', []
    except OSError as error:
        return {}, f'cannot write {path}: {error}', []
    return load_site_tags(path)[0], '', left


def pose_values(m: np.ndarray) -> tuple[float, ...]:
    """Return (x, y, z, qx, qy, qz, qw) of a 4x4 pose."""
    xyz, q = transform_parts(m)
    return (*xyz, *(float(v) for v in q))


def describe(m: np.ndarray) -> str:
    """Return 'xyz=(...) rpy=(...)' in metres and degrees."""
    xyz, q = transform_parts(m)
    rpy = (math.degrees(a) for a in rpy_from_quat(*q))
    return 'xyz=({:.3f}, {:.3f}, {:.3f}) rpy=({:.1f}, {:.1f}, {:.1f})'.format(*xyz, *rpy)


@dataclass(frozen=True)
class TagAverage:
    """Mean map pose of a tag over a recording and its spread."""

    pose: np.ndarray
    samples: int
    std_m: float
    std_yaw: float


def average(samples: list[np.ndarray]) -> TagAverage:
    """Average 4x4 poses: mean position, normalized mean quaternion (sign-aligned)."""
    positions = np.array([m[:3, 3] for m in samples])
    quats = np.array([quat_from_matrix(m) for m in samples])
    quats[quats @ quats[0] < 0.0] *= -1.0
    q = quat_normalize(tuple(quats.mean(axis=0)))
    yaws = [yaw_of(m) for m in samples]
    pose = make_transform(positions.mean(axis=0), q)
    std_m = float(positions.std(axis=0).max())
    return TagAverage(pose, len(samples), std_m, circular_std(yaws))


CIRCULAR = 'circular'  # the refusal of a tag map->odom comes from


def recordable(localized: bool, contributors: set[str], frames) -> tuple[tuple[str, ...], str]:
    """Return (frames that may be recorded, reason when none may): never a tag from itself."""
    if not localized:
        return (), 'not localized: localize from a tag, a pose estimate or assume_origin first'
    allowed = tuple(f for f in frames if f'tag:{f}' not in contributors)
    if not allowed:
        if not frames:
            return (), 'the tags file declares no tag: add the tags of the site to it first'
        circular = ', '.join(frames)
        return (), f'{CIRCULAR}: map->odom comes from these tags ({circular}), localize otherwise'
    return allowed, ''


@dataclass(frozen=True)
class RecordLimits:
    """When a recorded tag is good enough to be saved."""

    min_samples: int = 5
    max_std_m: float = 0.05
    max_std_yaw: float = math.radians(3.0)
    max_distance_m: float = math.inf  # farther detections are not recorded (the message)


@dataclass
class RecordSession:
    """Collects map->tag samples per frame until the session ends (no sleeping anywhere)."""

    frames: tuple[str, ...]
    end_time: float  # with window_sec: the deadline of the first detection, then the end
    limits: RecordLimits = field(default_factory=RecordLimits)
    samples: dict[str, list[np.ndarray]] = field(default_factory=dict)
    last_stamp: dict[str, float] = field(default_factory=dict)
    window_sec: float = 0.0  # > 0: the recording lasts this long from the first detection
    wait_sec: float = 0.0  # how long the first detection was waited for (the message)
    averages: dict[str, TagAverage] = field(default_factory=dict)  # result(): the saved ones
    held: dict[str, SiteTag] = field(default_factory=dict)  # the frames' tags at the start

    def add(self, frame: str, map_tag: np.ndarray, stamp: float, now: float = -math.inf) -> bool:
        """Add one detection (each detection stamp counts once); return True when used."""
        if frame not in self.frames or stamp <= self.last_stamp.get(frame, -math.inf):
            return False
        if not np.all(np.isfinite(map_tag)):
            return False
        if self.window_sec > 0.0 and not self.samples:  # the wait is over: the window starts
            self.end_time = max(stamp, now) + self.window_sec  # an older stamp: from now
        self.last_stamp[frame] = stamp
        self.samples.setdefault(frame, []).append(np.array(map_tag, dtype=float))
        return True

    def done(self, now: float) -> bool:
        """Return True once the recording time is over."""
        return now >= self.end_time

    def result(self) -> tuple[dict[str, np.ndarray], list[str]]:
        """Return (good tags, one line per frame) at the end of the session."""
        good, lines = {}, []
        for frame in self.frames:
            values = self.samples.get(frame, [])
            if not values and self.window_sec > 0.0:
                near = self.limits.max_distance_m
                near = f' closer than {near:g} m' if math.isfinite(near) else ''
                lines.append(f'{frame} not in view{near} within {self.wait_sec:g} s')
                continue
            if len(values) < self.limits.min_samples:
                lines.append(
                    f'{frame}: seen {len(values)} times (needs {self.limits.min_samples})'
                )
                continue
            avg = average(values)
            spread = (
                f'n={avg.samples} std={avg.std_m * 100:.1f}cm/{math.degrees(avg.std_yaw):.1f}deg'
            )
            if avg.std_m > self.limits.max_std_m or avg.std_yaw > self.limits.max_std_yaw:
                lines.append(f'{frame}: too noisy, not saved ({spread})')
                continue
            good[frame], self.averages[frame] = avg.pose, avg
            lines.append(f'{frame}: {describe(avg.pose)} {spread}')
        return good, lines
