"""side_camera.*: the side cameras' obstacles beside the body for lidar_sector_node."""

from __future__ import annotations

from dataclasses import replace
import time

from diagnostic_msgs.msg import DiagnosticArray
import numpy as np
from sensor_msgs.msg import PointCloud2

from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.pipeline import ScanResult
from dharma_perception.core.sectors import SectorLayout
from dharma_perception.core.side_camera import BesideBody, merge_points
from dharma_utils.math.transforms import transform_points
from dharma_utils.robot import RobotProfile
from dharma_utils.ros import SENSOR_LATEST
from dharma_utils.ros.diagnostics import status as diagnostic
from dharma_utils.ros.pointcloud import CloudError, read_xyz

REPORT_SEC = 1.0
NAME = 'lidar_sector: side camera'
FRESH = 'fresh: its obstacles near the body join safety_scan'


class SideCamera:
    """The newest side camera cloud's points beside the body, merged into safety_scan fresh."""

    def __init__(self, node, config: PerceptionConfig, robot: RobotProfile):
        self.node, self.config = node, config.side_camera
        self.base = robot.frames.base
        self.beside: BesideBody | None = None  # None: side_camera.enabled is off
        self._got: tuple[np.ndarray, float] | None = None  # (points kept, monotonic receipt)
        self._rejected = ''  # why the newest cloud was not taken
        if not self.config.enabled:
            return
        self.beside = BesideBody.of(config, robot)
        node.create_subscription(PointCloud2, self.config.topic, self.on_cloud, SENSOR_LATEST)
        self._diagnostics = node.create_publisher(DiagnosticArray, 'diagnostics', 10)
        node.every(REPORT_SEC, self.report, steady=True)
        node.log.info(
            'side camera obstacles near the body join safety_scan',
            topic=self.config.topic,
            max_age=self.config.max_age,
            max_distance=self.config.max_distance,
        )

    def on_cloud(self, msg: PointCloud2):
        """Keep the points of the newest cloud beside the body (base frame)."""
        received = time.monotonic()
        frame = msg.header.frame_id or self.base
        try:
            xyz = read_xyz(msg)
        except CloudError as error:
            self._reject(f'malformed cloud: {error}')
            return
        if frame != self.base:  # a camera frame fixed to the robot
            mount = self.node.tf.static(self.base, frame)
            if mount is None:
                self._reject(f'no TF {self.base} <- {frame}')
                return
            xyz = transform_points(mount, xyz)
        self._got = (self.beside.select(xyz[:, :2]), received)
        self._rejected = ''

    def _reject(self, why: str):
        self._got, self._rejected = None, why  # an older cloud is older still: not used either
        self.node.log.warning('side camera cloud not used', reason=why, throttle=5.0)

    def points(self) -> np.ndarray | None:
        """Return the fresh points beside the body (base xy); None: off or stale, nothing added."""
        if self.beside is None or self._got is None:
            return None
        xy, received = self._got
        return xy if time.monotonic() - received <= self.config.max_age else None

    def merged(self, result: ScanResult, layout: SectorLayout) -> ScanResult:
        """Return result with the fresh points in its safety and moving ranges (BLOCKED stays)."""
        xy = self.points()
        if xy is None or not len(xy) or result.blocked_reason:
            return result
        safety = merge_points(result.safety, layout.angle_min, layout.increment, xy)
        moving = result.moving  # a camera point is never known static: it joins safety_moving too
        if moving is not None:
            moving = merge_points(moving, layout.angle_min, layout.increment, xy)
        return replace(result, safety=safety, moving=moving)

    def status(self) -> tuple[str, str]:
        """Return (diagnostic level, message): WARN while stale, never ERROR."""
        if self.beside is None:
            return 'ok', 'off'
        if self._rejected:
            why = self._rejected
        elif self._got is None:
            why = f'nothing received on {self.config.topic}'
        else:
            age = time.monotonic() - self._got[1]
            if age <= self.config.max_age:
                return 'ok', FRESH
            why = f'the newest cloud is {age:.1f} s old (max_age {self.config.max_age} s)'
        return 'warn', f'stale, adds nothing (the band beside the body is skipped): {why}'

    def report(self):
        """Publish the state on diagnostics; warn in the log while stale."""
        level, message = self.status()
        if level != 'ok':
            self.node.log.warning('side camera', problem=message, throttle=5.0)
        msg = DiagnosticArray()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.status = [diagnostic(NAME, level, message, topic=self.config.topic)]
        self._diagnostics.publish(msg)
