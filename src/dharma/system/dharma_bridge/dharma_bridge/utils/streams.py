"""The streams the live session selects: camera JPEGs, the lidar scan, the map and the field."""

from __future__ import annotations

import functools
import math
import os
import time

from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import PointCloud2

from dharma_bridge.core.elements import decode_json
from dharma_bridge.core.lidar import Cloud, CloudError, scan
from dharma_bridge.core.streams import FrameCounter, next_due, selection, stream_asdus
from dharma_bridge.core.types import TypeId
from dharma_bridge.core.video import ffmpeg_command, rtsp_url, video_offer
from dharma_bridge.utils.layers import Layers
from dharma_bridge.utils.media import JpegFeed, Source, popen
from dharma_utils.ros import compat

CAMERA_TICK_SEC = 0.05  # a new JPEG waits this long at most (less for a high jpeg_max_fps)
NEWEST = QoSProfile(
    depth=1,
    history=QoSHistoryPolicy.KEEP_LAST,
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
)
"""Best effort, one deep: a busy bridge skips clouds instead of sending old ones."""


class Streams:
    """Run ffmpeg and the lidar subscription only while the live session wants their stream."""

    def __init__(self, node, link, config, robot, video_token: str = '', flush=None):
        self._node, self._link, self._base = node, link, robot.frames.base
        footprint = robot.footprint
        self._lock = node.lock  # the bridge's lock, shared with the ingress thread: seals hold it
        self._video, self._lidar, self._token = config.video, config.lidar, video_token
        self._flush = flush or (lambda: None)  # sends the sealed datagrams now
        margin = config.lidar.self_margin  # the robot's own points: wheels, legs, LiDAR guards
        self._body = None if footprint is None else (lambda xy: footprint.contains(xy, margin))
        video = self._video
        self.cameras = video.cameras if video.host else ()  # no host: no video and no camera
        self.video = video_offer(
            video.host, video.webrtc_port, self.cameras, video.paths, video.user, video_token
        )
        self._paths = dict(zip(video.cameras, video.paths))
        self.wants = None  # the live session's Wants; None without a session
        self._frames = FrameCounter()
        self._jpeg_due = self._scan_due = self._scan_sent = -math.inf
        self.layers = Layers(node, config, robot, self._send)  # the map and the field
        self.camera = None
        if self.cameras:
            cpus = video.ffmpeg_cpus
            spawn = functools.partial(popen, cpus=cpus) if cpus else popen
            self.camera = JpegFeed(self._command, node.log, secrets=(video_token,), spawn=spawn)
            missing = ','.join(str(c) for c in sorted(set(cpus) - set(range(os.cpu_count() or 0))))
            if missing:
                node.log.warning('video.ffmpeg_cpus: no such CPU', cpus=missing)
            node.every(min(CAMERA_TICK_SEC, 0.5 / video.jpeg_max_fps), self._tick, steady=True)
        # resolved now: a bad name stops the node at its start, not at the first session
        topic = self._lidar.topic
        self.topic = compat.resolve_topic_name(node, topic) if topic else ''
        self._subscription = None

    def open(self, streams: dict, fresh: bool):
        """Take the streams of a session open; fresh: a new session, from nothing wanted."""
        self._select(streams, None if fresh else self.wants)

    def select(self, element: bytes):
        """Take a stream selection (C_SS_NA_1) of the live session; a broken one is ignored."""
        body = decode_json(element)
        if body is not None and self.wants is not None:
            self._select(body, self.wants)

    def end(self):
        """Want no stream: the live session ended (ffmpeg and the subscription stop)."""
        self.wants = None
        self._follow()

    def close(self):
        """Stop ffmpeg (node shutdown)."""
        if self.camera is not None:
            self.camera.close()

    def _select(self, body, before):
        self.wants = selection(body, self.cameras, self._video.jpeg_max_fps, before)
        self._follow()

    def _follow(self):
        wants = self.wants
        if self.camera is not None:
            source = None
            if wants is not None and wants.camera:
                source = Source(wants.camera_name, self._paths[wants.camera_name], wants.fps)
            if source != self.camera.wanted:  # another camera, rate or session: a beat of its own
                self._jpeg_due = -math.inf
            self.camera.want(source)
        self._subscribe(bool(self.topic) and wants is not None and wants.lidar)
        self.layers.follow(wants)

    @property
    def offered(self) -> list:
        """Return the layers the app may want besides the cameras: lidar, map, field."""
        return (['lidar'] if self.topic else []) + self.layers.offered

    def state(self) -> dict:
        """Return state.layers: lidar, map and field, each with its state word."""
        lidar = 'unavailable'
        if self.topic:
            lidar = 'off'
            if self.wants is not None and self.wants.lidar:
                fresh = time.monotonic() - self._scan_sent <= max(2.0, 2.0 / self._lidar.hz)
                lidar = 'ok' if fresh else 'waiting'
        return {'lidar': {'state': lidar}, **self.layers.state()}

    def send(self, kind: int, payload: bytes) -> bool:
        """Send payload as one frame of type kind to the live session; False without one."""
        return self._send(kind, payload)

    def _send(self, kind: int, payload: bytes) -> bool:
        if self._link.live is None:
            return False
        for asdu in stream_asdus(kind, self._frames.next(), payload):
            with self._lock:  # one segment per hold: a JPEG never keeps a STOP waiting long
                self._link.send(asdu)
                self._flush()
            self._lock.give_way()  # else this loop takes the lock again before a woken ingress
        return True

    # camera -------------------------------------------------------------------------------

    def _command(self, source: Source) -> list:
        video = self._video
        url = rtsp_url(video.host, video.rtsp_port, source.path, video.user, self._token)
        return ffmpeg_command(url, source.fps, video.jpeg_width, video.jpeg_quality)

    def _tick(self):
        """Follow the wanted camera; send its newest JPEG when the frame rate allows one."""
        now = time.monotonic()
        self.camera.poll(now)
        source = self.camera.wanted
        if source is None or now < self._jpeg_due:
            return
        jpeg = self.camera.take()
        if jpeg is not None and self._send(TypeId.M_CF_NA_1, jpeg):
            self._jpeg_due = next_due(self._jpeg_due, now, 1.0 / source.fps)

    # lidar --------------------------------------------------------------------------------

    def _subscribe(self, on: bool):
        node = self._node
        if on and self._subscription is None:
            self._subscription = node.create_subscription(
                PointCloud2, self._lidar.topic, node.guarded(self._on_cloud), NEWEST
            )
        elif not on and self._subscription is not None:
            node.destroy_subscription(self._subscription)
            self._subscription = None

    def _on_cloud(self, msg: PointCloud2):
        """Send the cloud as a scan when lidar.hz allows one; rclpy converts every cloud anyway."""
        now = time.monotonic()
        if now < self._scan_due:
            return
        payload = self._scan(msg)
        if payload is not None and self._send(TypeId.M_LS_NA_1, payload):
            self._scan_due = next_due(self._scan_due, now, 1.0 / self._lidar.hz)
            self._scan_sent = now

    def _scan(self, msg: PointCloud2) -> bytes | None:
        """Return the scan of a cloud in the base frame; None while its mount TF is missing."""
        frame = msg.header.frame_id or self._base
        mount = None
        if frame != self._base:
            mount = self._node.tf.static(self._base, frame)
            if mount is None:
                self._node.log.warning(
                    'lidar scan waits for the mount TF', target=self._base, source=frame,
                    throttle=5.0,
                )  # fmt: skip
                return None
        fields = {f.name: (f.offset, f.datatype) for f in msg.fields}
        cloud = Cloud(
            msg.data, msg.width, msg.height, msg.point_step, msg.row_step, fields,
            bool(msg.is_bigendian),
        )  # fmt: skip
        try:
            return scan(cloud, mount, self._lidar.max_points, self._lidar.range_m, self._body)
        except CloudError as error:
            self._node.log.warning('lidar cloud not sent', reason=str(error), throttle=5.0)
            return None
