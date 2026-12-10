"""The app's map and field layers: the lidar map of registered clouds, the field of the mux."""

from __future__ import annotations

import math
import time

import numpy as np
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Empty, String

from dharma_bridge.core.lidar import Cloud, CloudError, xyz_view
from dharma_bridge.core.lidarmap import VoxelMap, cloud_points, map_payload, transformed
from dharma_bridge.core.types import TypeId
from dharma_bridge.utils.side_camera import SideCameraLayer
from dharma_utils.ros import EVENTS, SENSOR_LATEST, compat

FAST_LIO_CLOUD = '/cloud_registered'  # FAST-LIO's scan in its world frame, after its voxel filter
WAITING_SEC = 2.0  # the field view with nothing for this long reports 'waiting'
RESEND = 5  # an unchanged map is sent again every RESEND periods only (lost datagrams)
MAX_FIELD_BYTES = 65536  # a larger field view is not forwarded
NO_MAP = 'no registered cloud: odometry is not fast_lio and lidar_map.topic is empty'


def map_topic(topic: str, method: str) -> str:
    """Return the registered cloud of the map: lidar_map.topic, else FAST-LIO's, else ''."""
    return topic or (FAST_LIO_CLOUD if method == 'fast_lio' else '')


class Layers:
    """Subscribe the map's clouds and the field view only while the live session wants them."""

    def __init__(self, node, config, robot, send):
        self._node, self._send = node, send  # send(kind, payload) -> bool
        self._map, self._frames = config.lidar_map, robot.frames
        self._base_height = robot.base_height
        topic = map_topic(self._map.topic, robot.odometry.method)
        self.map_topic = compat.resolve_topic_name(node, topic) if topic else ''
        field = config.field_view.topic
        self.field_topic = compat.resolve_topic_name(node, field) if field else ''
        obstacles = config.side_camera.obstacles_topic
        self.side_camera = SideCameraLayer(node, obstacles, robot.frames.base, send)
        self.voxels = VoxelMap(self._map.voxel_m, self._map.max_points, self._map.radius_m)
        self._subs = {}  # 'map' or 'field' -> subscription
        self._wants = (False, False)
        self._add_due = -math.inf
        self._reason = 'no registered cloud yet'
        self._sent = {'map': -math.inf, 'field': -math.inf}  # monotonic time of the last send
        self._version, self._last = 0, None  # the map's changes; (version, map <- odom) sent
        self._skipped = 0
        if self.map_topic:  # the frame of the voxels ends with the odometry, wanted or not
            node.create_subscription(Empty, 'odometry/restarted', self._on_restart, EVENTS)
            node.every(self._map.period_sec, self._send_map, steady=True)

    @property
    def offered(self) -> list:
        """Return the layers this robot has: map (a registered cloud), field, side_camera."""
        own = [name for name, on in (('map', self.map_topic), ('field', self.field_topic)) if on]
        return own + self.side_camera.offered

    def follow(self, wants):
        """Subscribe or unsubscribe for the wants of the live session (None: no session)."""
        self._wants = (wants is not None and wants.map, wants is not None and wants.field)
        self._switch('map', self.map_topic, PointCloud2, self._on_cloud, self._wants[0])
        self._switch('field', self.field_topic, String, self._on_field, self._wants[1])
        self.side_camera.follow(wants is not None and wants.side_camera)

    def state(self) -> dict:
        """Return state.layers' map and field: their state word and what the app needs."""
        now = time.monotonic()
        out = {'map': self._map_state(now), 'field': {'state': 'unavailable'}}
        if self.field_topic:
            out['field'] = {'state': self._word('field', self._wants[1], now)}
        out.update(self.side_camera.state(now))  # only with its topic
        return out

    def _map_state(self, now: float) -> dict:
        if not self.map_topic:
            return {'state': 'unavailable', 'reason': NO_MAP}
        out = {'state': self._word('map', self._wants[0], now), 'points': len(self.voxels)}
        out['voxel'] = self._map.voxel_m
        if out['state'] == 'ok' and not out['points']:  # only empty maps sent so far
            out['state'] = 'waiting'
        if out['state'] == 'waiting':
            out['reason'] = self._reason
        return out

    def _word(self, name: str, wanted: bool, now: float) -> str:
        if not wanted:
            return 'off'
        quiet = WAITING_SEC if name == 'field' else (RESEND + 1) * self._map.period_sec
        return 'ok' if now - self._sent[name] <= quiet else 'waiting'

    def _switch(self, name: str, topic: str, kind, callback, on: bool):
        node, sub = self._node, self._subs.get(name)
        if on and topic and sub is None:
            self._subs[name] = node.create_subscription(
                kind, topic, node.guarded(callback), SENSOR_LATEST
            )
            if name == 'map':  # a new subscriber: the next cloud and the map at once
                self._add_due, self._last = -math.inf, None
        elif not on and sub is not None:
            node.destroy_subscription(self._subs.pop(name))

    # map ----------------------------------------------------------------------------------

    def _on_restart(self, _msg: Empty):
        self.voxels.clear()
        self._version += 1
        self._reason = 'odometry restarted, building the map again'
        self._node.log.info('lidar map cleared: odometry restarted')

    def _on_cloud(self, msg: PointCloud2):
        """Add the newest cloud to the map, at most lidar_map.integrate_hz times a second."""
        now = time.monotonic()
        if now < self._add_due:
            return
        self._add_due = now + 1.0 / self._map.integrate_hz
        tf, odom = self._node.tf, self._frames.odom
        mount = tf.lookup(odom, msg.header.frame_id or odom)
        robot = tf.lookup(odom, self._frames.base)
        if mount is None or robot is None:
            self._reason = f'waiting for TF: {tf.error}'
            return
        fields = {f.name: (f.offset, f.datatype) for f in msg.fields}
        cloud = Cloud(msg.data, msg.width, msg.height, msg.point_step, msg.row_step, fields,
                      bool(msg.is_bigendian))  # fmt: skip
        try:
            xyz = transformed(cloud_points(xyz_view(cloud)), mount.matrix)
        except CloudError as error:
            self._reason = f'cloud not read: {error}'
            return
        x, y, z = robot.matrix[:3, 3]
        floor = z - self._base_height  # odom is level: the floor under the robot
        band = (floor + self._map.min_height_m, floor + self._map.max_height_m)
        before = self.voxels.keys
        self.voxels.add(xyz, (x, y), band)
        if not np.array_equal(before, self.voxels.keys):
            self._version += 1
        if self._sent['map'] < 0.0:
            self._reason = 'map not sent yet'

    def _send_map(self):
        """Send the whole map in the map frame, map <- odom as it is now."""
        if not self._wants[0]:
            return
        matrix = np.eye(4)  # an empty map (it clears the app's) needs no transform
        if len(self.voxels):
            at = self._node.tf.lookup(self._frames.map, self._frames.odom)
            if at is None:
                self._reason = f'no map -> odom yet: {self._node.tf.error}'
                return
            matrix = at.matrix
        last, self._skipped = self._last, self._skipped + 1
        same = last is not None and last[0] == self._version
        if same and np.allclose(last[1], matrix, atol=1e-3) and self._skipped < RESEND:
            return  # unchanged: the app keeps the last map
        payload = map_payload(transformed(self.voxels.points(), matrix))
        if self._send(TypeId.M_LM_NA_1, payload):
            self._sent['map'], self._skipped = time.monotonic(), 0
            self._last = (self._version, matrix)

    # field --------------------------------------------------------------------------------

    def _on_field(self, msg: String):
        """Forward control_mux_node's field view as it is (the JSON the app reads)."""
        data = msg.data.encode()
        if len(data) > MAX_FIELD_BYTES:
            self._node.log.warning('field view too large, not sent', size=len(data), throttle=5.0)
        elif self._send(TypeId.M_FV_NA_1, data):
            self._sent['field'] = time.monotonic()
