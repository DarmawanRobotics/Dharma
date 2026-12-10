"""lidar_sector_node: LiDAR (and depth camera) points -> front and 360 sector scans."""

from __future__ import annotations

import time

from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from visualization_msgs.msg import MarkerArray

from dharma_interfaces.msg import SectorScan
from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.depth import DepthCloud, DepthFilter
from dharma_perception.core.pipeline import Frame, ScanResult, SectorPipeline
from dharma_perception.core.preview import thin
from dharma_perception.inputs import (
    INPUTS,
    AdapterUnavailableError,
    BlindInputError,
    Cloud,
    InputAdapter,
    InputError,
)
from dharma_perception.utils.conversions import sector_scan
from dharma_perception.utils.floor_height import FloorHeight
from dharma_perception.utils.heads import HeadMounts
from dharma_perception.utils.leveling import TiltSource
from dharma_perception.utils.markers import scan_markers
from dharma_perception.utils.side_camera import SideCamera
from dharma_utils.config import ConfigError
from dharma_utils.ros import COMMAND, SENSOR, SENSOR_LATEST, DharmaNode, run
from dharma_utils.ros.pointcloud import CloudError, read_xyz, xyz_cloud
from dharma_utils.ros.time import to_sec, to_stamp

WATCHDOG_SEC = 0.1
LEGACY_TYPES = {'livox': 'livox_custom'}  # input.type values from before the adapters
FLOOR_LOG_SEC = 60.0  # how often the fitted floor (the camera mount as seen) is logged


class LidarSectorNode(DharmaNode):
    """Bins LiDAR points into sectors for avoidance (front) and the protective field (360)."""

    def __init__(self, **kwargs):
        super().__init__('lidar_sector_node', **kwargs)
        self.config = self.declare_config(PerceptionConfig).value
        self.robot = self.declare_robot().value
        self.pipeline = SectorPipeline(self.config, self.robot)
        self.input_type = LEGACY_TYPES.get(self.config.input.type, self.config.input.type)
        self.input = self._adapter(self.input_type)
        self.base = self.robot.frames.base
        self._last_ok = time.monotonic()
        if self.config.input.frame:
            self.tf.static(self.base, self.config.input.frame)  # start listening now
        self._front_pub = self._scan_pub('perception/sector_scan')
        self._safety_pub = self._scan_pub('perception/safety_scan', self.config.safety.enabled)
        # with every safety_scan, right after it: the same scan without the static obstacles
        self._moving_pub = self._scan_pub('perception/safety_moving', self.config.moving.enabled)
        self._unseen_pub, self.heads = None, None
        if self.pipeline.seeing is not None:
            self.heads = HeadMounts(self, self.pipeline.seeing, self.config.visibility)
            self._unseen_pub = self._scan_pub('perception/safety_unseen')
        self._markers_pub = (
            self.create_publisher(MarkerArray, 'perception/obstacles', 1)
            if self.config.publish_markers
            else None
        )
        # Every cloud read, thinned: the app's lidar view (dharma_bridge) and the LiDAR's rate
        # and stamps for health_monitor_node, so neither takes the whole cloud.
        self._preview_pub = self.create_publisher(PointCloud2, 'perception/cloud_preview', SENSOR)
        self._subscribe(self.config.input)
        self.depth = DepthFilter(self.config, self.robot) if self.config.depth.enabled else None
        self._depth_last = None  # (newest DepthCloud, monotonic time its cloud arrived)
        self._floor_logged = -FLOOR_LOG_SEC
        self.floor_height = FloorHeight(self, self.config.filter, self.robot.base_height)
        self.side_camera = SideCamera(self, self.config, self.robot)  # side_camera.enabled
        if self.depth is not None:
            self.tf.static(self.base, self.config.depth.frame)
            self.create_subscription(
                PointCloud2, self.config.depth.topic, self.on_depth, SENSOR_LATEST
            )
        self.every(WATCHDOG_SEC, self._watchdog, steady=True)
        self.leveling = TiltSource(self, self.config)  # odom -> base TF, else the robot's IMU
        self.log.info(
            'lidar sectors ready',
            input=self.config.input.type,
            front=self.pipeline.front.num_sectors,
            safety=self.pipeline.safety.num_sectors,
            base=self.base,
            depth=self.config.depth.topic if self.depth is not None else 'off',
            level=self.leveling.describe(),
            visibility=','.join(self.config.visibility.heads) if self._unseen_pub else 'off',
        )

    def destroy_node(self):
        """Stop the IMU's thread, then destroy the node."""
        leveling = getattr(self, 'leveling', None)  # None: __init__ raised before it
        if leveling is not None:
            leveling.close()
        return super().destroy_node()

    def _scan_pub(self, topic: str, enabled: bool = True):
        """Return a SectorScan publisher on topic, or None when not enabled."""
        return self.create_publisher(SectorScan, topic, COMMAND) if enabled else None

    def _adapter(self, name: str) -> InputAdapter:
        """Return the input adapter registered under name; raise ConfigError when none is."""
        try:
            return INPUTS.create(name, self.config)
        except KeyError as error:
            raise ConfigError([f'input.type: {error.args[0]}']) from None

    def _subscribe(self, cfg):
        livox = self.input_type == 'livox_custom'
        topic = cfg.livox_topic if livox else cfg.pointcloud_topic  # every other adapter
        try:
            message = self.input.message_type()
        except AdapterUnavailableError as error:
            self.log.error(
                'input not available, scans stay BLOCKED', type=cfg.type, reason=str(error),
                topic=topic,
            )  # fmt: skip
            return
        raw = self.input.raw
        # only the newest cloud: one that waited behind another is older than the scan age limit
        self.create_subscription(message, topic, self.on_input, SENSOR_LATEST, raw=raw)

    def on_input(self, msg):
        """Process one message of the input topic (serialized bytes for a raw adapter)."""
        try:
            cloud = self.input.read(msg)
        except BlindInputError as error:  # the sensor says it sees nothing: fail closed now
            self.log.error('input blind, scans BLOCKED', reason=str(error), throttle=2.0)
            now = self.now_sec()
            self._publish(now, self.pipeline.blocked(f'input blind: {error}'))
            return
        except InputError as error:
            self.log.error('cloud dropped', reason=str(error), throttle=2.0)
            return
        self._preview(cloud)
        self._guarded(cloud)

    def _preview(self, cloud: Cloud):
        """Publish the cloud thinned, with its frame and stamp, while anyone subscribes."""
        if self._preview_pub.get_subscription_count() == 0:
            return
        try:
            header = Header(frame_id=cloud.frame_id or self.config.input.frame)
            header.stamp = to_stamp(cloud.stamp)
            points = thin(cloud.xyz, self.config.preview.max_points)
            self._preview_pub.publish(xyz_cloud(header, points))
        except Exception:  # the preview never costs the scans
            self.log.exception('cloud preview not published', throttle=5.0)

    def on_depth(self, msg: PointCloud2):
        """Filter one depth camera cloud into obstacles: the next LiDAR scan merges the newest."""
        received = time.monotonic()
        try:
            cloud = self._filter_depth(msg, received)
        except Exception:
            self.log.exception('depth cloud processing failed', throttle=2.0)
            self.depth.reset()
            cloud = DepthCloud.unusable('internal error')
        self._depth_last = (cloud, received)

    def _depth_now(self) -> DepthCloud | None:
        """Return the newest depth cloud (unusable when too old); None: no depth camera."""
        if self.depth is None:
            return None
        if self._depth_last is None:
            return DepthCloud.unusable('no cloud yet')
        cloud, received = self._depth_last
        age = time.monotonic() - received
        if age > self.config.depth.timeout_sec:
            return DepthCloud.unusable(f'no cloud for {age:.1f} s')
        return cloud

    def _filter_depth(self, msg: PointCloud2, received: float) -> DepthCloud:
        frame_id = msg.header.frame_id or self.config.depth.frame
        try:
            xyz = read_xyz(msg)
        except CloudError as error:
            self.depth.reset()
            return DepthCloud.unusable(f'malformed cloud: {error}')
        mount = self.tf.static(self.base, frame_id)
        if mount is None:
            self.depth.reset()
            return DepthCloud.unusable(f'no TF {self.base} <- {frame_id}')
        tilt = None
        if self.config.filter.leveled:
            tilt = self.leveling.at(to_sec(msg.header.stamp)).tilt
        cloud = self.depth.process(xyz, mount, tilt, received)  # confirmed in arrival time
        self._log_floor(cloud)
        return cloud

    def _log_floor(self, cloud: DepthCloud):
        """Log the floor the camera sees now and then: a steady offset is a mount to correct."""
        now = time.monotonic()
        quiet = now - self._floor_logged < FLOOR_LOG_SEC
        if quiet or cloud.reason or not self.config.depth.floor_fit:
            return
        self._floor_logged = now
        floor = cloud.floor
        if not floor.fitted:
            self.log.info('depth camera: nominal floor kept', reason=floor.note)
            return
        pitch, roll = floor.mount_error_deg
        self.log.info(
            'depth camera floor fitted: the mount looks this far off its TF',
            pitch_deg=round(pitch, 1),
            roll_deg=round(roll, 1),
            floor_m=round(floor.c, 3),
        )

    def _guarded(self, cloud: Cloud):
        try:
            self._process(cloud)
        except Exception:
            self.log.exception('cloud processing failed, scans BLOCKED', throttle=2.0)
            self._publish(cloud.stamp, self.pipeline.blocked('internal error'))

    def _process(self, cloud: Cloud):
        frame_id, stamp = cloud.frame_id or self.config.input.frame, cloud.stamp
        if not frame_id:
            self.log.warning(
                'cloud without a frame and input.frame is not set, scans BLOCKED', throttle=2.0
            )
            self._publish(stamp, self.pipeline.blocked('no sensor frame'))
            return
        mount = self.tf.static(self.base, frame_id)
        if mount is None:
            self.log.warning(
                'waiting for the sensor mount TF', source=frame_id, target=self.base,
                error=self.tf.error, throttle=2.0,
            )  # fmt: skip
            self._publish(stamp, self.pipeline.blocked(f'no TF {self.base} <- {frame_id}'))
            return
        if self.heads is not None:
            self.heads.update()
        level = self.leveling.at(stamp)  # roll/pitch: filter.level_source first, then the other
        depth = self._depth_now()
        frame = Frame(
            cloud.xyz, mount, stamp, level.tilt, level.pose, cloud.rays, cloud.planar,
            self.floor_height.now(),
        )  # fmt: skip
        result = self.pipeline.process(frame, depth)
        result = self.side_camera.merged(result, self.pipeline.safety)  # the band beside the body
        if depth is not None and depth.reason and not result.blocked_reason:
            self.log.warning(
                'depth camera not merged: scans from the LiDAR alone',
                reason=depth.reason,
                throttle=5.0,
            )
        if result.floor is not None and not result.floor.fitted:
            self.log.warning(
                'LiDAR floor fit not used: band bottom filter.height_min on the nominal floor',
                reason=result.floor.note, throttle=10.0,
            )  # fmt: skip
        if result.blocked_reason:
            self.log.warning('scans BLOCKED', reason=result.blocked_reason, throttle=2.0)
        else:
            self._last_ok = time.monotonic()
        self._publish(stamp, result)

    def _watchdog(self):
        """Publish BLOCKED scans while no usable cloud arrives (sensor or driver down)."""
        silent = time.monotonic() - self._last_ok
        if silent > self.config.input.timeout_sec:
            self.log.warning('no usable LiDAR data, scans BLOCKED', silent=silent, throttle=5.0)
            now = self.now_sec()
            self._publish(now, self.pipeline.blocked(f'no usable cloud for {silent:.1f} s'))

    def _publish(self, stamp: float, result: ScanResult):
        header = Header(frame_id=self.base, stamp=to_stamp(stamp))
        self._front_pub.publish(sector_scan(header, self.pipeline.front, result.front))
        if self._safety_pub is not None:
            self._safety_pub.publish(sector_scan(header, self.pipeline.safety, result.safety))
        if self._moving_pub is not None:  # right after it; no ranges of its own: all moving
            moving = result.safety if result.moving is None else result.moving
            self._moving_pub.publish(sector_scan(header, self.pipeline.safety, moving))
        if self._unseen_pub is not None:
            unseen = result.unseen if result.unseen is not None else self.pipeline.safety.blocked()
            self._unseen_pub.publish(sector_scan(header, self.pipeline.safety, unseen))
        if self._markers_pub is not None:
            marker_header = Header(frame_id=self.base)  # stamp 0: RViz uses the latest TF
            self._markers_pub.publish(
                scan_markers(marker_header, self.pipeline.front, self.pipeline.safety, result)
            )


def main(args=None):
    """Run lidar_sector_node."""
    # Two threads: the TF listener's own callback group runs while a cloud is processed. With one,
    # a 2 MB cloud per scan starves /tf on a slow computer, odom -> base_link falls seconds behind
    # and every scan is BLOCKED (no roll/pitch). The node's other callbacks share the default
    # mutually exclusive group, so they still never run at the same time.
    run(LidarSectorNode, threads=2, args=args)


if __name__ == '__main__':
    main()
