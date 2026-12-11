"""The side-camera node in the app's words: its status in the state, its obstacles as a layer."""

from __future__ import annotations

from dataclasses import dataclass, replace
import json
import math

import numpy as np

from dharma_bridge.core.elements import encode_json
from dharma_bridge.core.lidar import Cloud, spread, xyz_view
from dharma_bridge.core.streams import positive
from dharma_utils.config import param

STATES = ('ok', 'degraded', 'down', 'off', 'learning')  # the node's words, and the app's
CAMERAS = ('left', 'right')  # the order of the state's fps
STALE_SEC = 3.0  # an older status (or none this long after the start) is down
EVERY_SEC = 1.0  # the state carries side_camera this often, and at once when its state changes
MODE = 'shadow'  # the node publishes and records only: it never slows or stops the robot
LAYER = 'side_camera'  # the layer's name: welcome layers, stream selection, state layers
MAX_POINTS = 200  # obstacle points of one layer frame at most, spread evenly
LAYER_HZ = 2.0  # layer frames sent at most
WAITING_SEC = 2.0  # the layer wanted with nothing sent for this long reports 'waiting'
NEAR = 0.5  # a near value above this: near-blocked (the node sends 0 or 1)


@dataclass(frozen=True)
class SideCameraConfig:
    """The side-camera node's topics; empty: no side_camera in the state, no side_camera layer."""

    status_topic: str = param(
        '', live=False, doc='std_msgs/String JSON status of the side-camera node; empty: none'
    )
    obstacles_topic: str = param(
        '',
        live=False,
        doc='its obstacles, PointCloud2 x y z near in the base frame; empty: no layer',
    )


def status_view(text: str) -> dict | None:
    """Return the state's side_camera of a status JSON; None without a known state."""
    try:
        status = json.loads(text)
    except (ValueError, RecursionError):
        return None
    if not isinstance(status, dict) or status.get('state') not in STATES:
        return None
    cameras = status.get('cameras')
    cameras = cameras if isinstance(cameras, dict) else {}
    fps = [round(_figure(cameras.get(name), 'fps'), 1) for name in CAMERAS]
    count = sum(int(_figure(camera, 'obstacles')) for camera in cameras.values())
    return {'state': status['state'], 'fps': fps, 'obstacles': count, 'mode': MODE}


def _figure(camera, key: str) -> float:
    """Return camera[key] when it is a finite number above 0, else 0."""
    return (positive(camera.get(key)) or 0.0) if isinstance(camera, dict) else 0.0


def down_view() -> dict:
    """Return the state's side_camera while the node is silent: no frames."""
    return {'state': 'down', 'fps': [0.0] * len(CAMERAS), 'obstacles': 0, 'mode': MODE}


class StatusKeeper:
    """The newest side-camera status, and when the state carries it."""

    def __init__(self, start: float):
        self._view, self._at = None, start  # the newest good status and when it came
        self._sent, self._sent_at = None, -math.inf

    def take(self, text: str, now: float):
        """Keep a status; a broken one keeps the last good one, which goes stale."""
        view = status_view(text)
        if view is not None:
            self._view, self._at = view, now

    def current(self, now: float) -> dict | None:
        """Return the newest status; down when stale; None before the first within STALE_SEC."""
        if now - self._at > STALE_SEC:
            return down_view()
        return self._view

    def view(self, now: float) -> dict | None:
        """Return side_camera for the next state, or None: the state leaves it out."""
        view = self.current(now)
        if view is None:
            return None
        changed = self._sent is None or view['state'] != self._sent['state']
        if not changed and now - self._sent_at < EVERY_SEC:
            return None
        self._sent, self._sent_at = view, now
        return view


def obstacles(cloud: Cloud) -> tuple:
    """Return x, y (n, 2) and near (n,) of the finite points of an obstacle cloud."""
    fields = dict(cloud.fields)
    has_near = 'near' in fields
    if has_near:  # read as the third value: x, y and near share the node's float32
        fields['z'] = fields['near']
    rows = xyz_view(replace(cloud, fields=fields)).reshape(-1)
    xy = np.column_stack([rows['x'], rows['y']]).astype(np.float64)
    near = rows['z'] > NEAR if has_near else np.zeros(len(rows), dtype=bool)
    finite = np.isfinite(xy).all(axis=1)
    return xy[finite], near[finite]


def layer_json(xy: np.ndarray, near: np.ndarray) -> dict:
    """Return the layer frame: at most MAX_POINTS points spread evenly, in cm steps."""
    keep = spread(len(xy), MAX_POINTS)
    points = np.round(xy[keep], 2) + 0.0  # + 0.0: no -0.0
    return {'layer': LAYER, 'points': points.tolist(), 'near': [bool(n) for n in near[keep]]}


def layer_payload(cloud: Cloud) -> bytes:
    """Return the layer frame of an obstacle cloud as JSON; raise CloudError."""
    return encode_json(layer_json(*obstacles(cloud)))
