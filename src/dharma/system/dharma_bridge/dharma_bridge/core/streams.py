"""Streams: one frame counter per robot, segment ASDUs, the route JSON and what is wanted."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math

from dharma_bridge.core.asdu import Asdu
from dharma_bridge.core.elements import encode_json, split_segments
from dharma_bridge.core.types import Cause

FLAGS = ('camera', 'lidar', 'video', 'map', 'field', 'side_camera')
# the lowest camera_fps, as the lowest video.jpeg_max_fps: a JPEG every 2 s, well inside the 10 s
# after which a silent ffmpeg counts as failed
MIN_FPS = 0.5


class FrameCounter:
    """Frame numbers shared by every stream of the robot; wraps at 2^32."""

    def __init__(self, start: int = 0):
        self._frame = start & 0xFFFFFFFF

    def next(self) -> int:
        """Return the next frame number."""
        self._frame = (self._frame + 1) & 0xFFFFFFFF
        return self._frame


def stream_asdus(kind: int, frame: int, payload: bytes, cause: int = Cause.PERIODIC) -> list:
    """Return the ASDUs that carry payload as one frame of type kind."""
    return [Asdu(kind, cause, ((0, s.encode()),)) for s in split_segments(frame, payload)]


def evenly(count: int, keep: int) -> list:
    """Return at most keep indexes spread evenly over range(count), first and last kept."""
    if count <= keep:
        return list(range(count))
    if keep <= 1:
        return [0][:keep]
    return sorted({round(i * (count - 1) / (keep - 1)) for i in range(keep)})


def route_rows(points, max_points: int) -> list:
    """Return [x, y, dwell] rows in metres, thinned to max_points with every stop point kept."""
    stops = [i for i, p in enumerate(points) if p[2] > 0.0]
    others = max(2, max_points - len(stops))
    kept = sorted(set(evenly(len(points), others)) | set(stops))
    return [[round(points[i][0], 3), round(points[i][1], 3), round(points[i][2], 1)] for i in kept]


def route_payload(points, max_points: int) -> bytes:
    """Return the route JSON, (x, y, dwell) in metres; thinned with every stop point kept."""
    return encode_json({'t': 'route', 'points': route_rows(points, max_points)})


@dataclass(frozen=True)
class Wants:
    """The live session's stream selection: JPEG frames, lidar scans, WebRTC, map and field."""

    camera: bool = False
    lidar: bool = False
    video: bool = False  # WebRTC plays: nothing to do for the bridge
    fps: float = 0.0
    camera_name: str = ''
    map: bool = False  # the lidar map (M_LM_NA_1)
    field: bool = False  # the protective field view (M_FV_NA_1)
    side_camera: bool = False  # the side-camera obstacles (M_FV_NA_1, layer side_camera)


def selection(body, cameras, max_fps: float, before: Wants | None = None) -> Wants:
    """Return the wants after a session open's streams or a C_SS_NA_1 (before None: a new one)."""
    default = cameras[0] if cameras else ''
    wants = before if before is not None else Wants(fps=max_fps, camera_name=default)
    if not isinstance(body, dict):
        return wants
    changes = {name: body[name] for name in FLAGS if isinstance(body.get(name), bool)}
    fps = positive(body.get('camera_fps'))
    if fps is not None:
        changes['fps'] = min(max(fps, MIN_FPS), max_fps)
    name = body.get('camera_name')
    if isinstance(name, str):
        changes['camera_name'] = name if name in cameras else default
    return replace(wants, **changes)


def positive(value) -> float | None:
    """Return value as a float when it is a finite number above 0, else None."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        number = float(value)
    except OverflowError:  # a JSON integer beyond any float
        return None
    return number if math.isfinite(number) and number > 0 else None


def next_due(due: float, now: float, interval: float) -> float:
    """Return when a stream may send again after now: on its beat, or an interval after a pause."""
    return due + interval if now - due < interval else now + interval
