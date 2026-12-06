"""lidar_sector_node: LiDAR (and depth camera) points -> front and 360 sector scans."""

from __future__ import annotations

import time

from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from visualization_msgs.msg import MarkerArray

from dharma_interfaces.msg import SectorScan
from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.depth import DepthCloud, DepthFilter
from dharma_perception.core.filtering import tilt_rotation
from dharma_perception.core.pipeline import Frame, ScanResult, SectorPipeline
from dharma_perception.core.slots import (
    MALFORMED,
    NO_TF,
    OK,
    UNAVAILABLE,
    WRONG_FRAME,
    Slot,
    Slots,
    Source,
    sources,
)
from dharma_perception.inputs import INPUTS, AdapterUnavailableError, InputAdapter, InputError
from dharma_perception.inputs.base import Cloud
from dharma_perception.utils.conversions import sector_scan
from dharma_perception.utils.diagnostics import PERIOD_SEC, lidar_statuses, scan_status
from dharma_perception.utils.markers import scan_markers
from dharma_utils.config import ConfigError
from dharma_utils.math import Pose2D
from dharma_utils.ros import COMMAND, SENSOR, DharmaNode, run
from dharma_utils.ros.pointcloud import CloudError, read_xyz
from dharma_utils.ros.time import to_sec, to_stamp

WATCHDOG_SEC = 0.1
FLOOR_LOG_SEC = 60.0  # how often the fitted floor (the camera mount as seen) is logged


class LidarSectorNode(DharmaNode):
    """Bins LiDAR points into sectors for avoidance (front) and the protective field (360)."""

    def __init__(self, **kwargs):
        super().__init__('lidar_sector_node', **kwargs)
        self.config = self.declare_config(PerceptionConfig).value
        self.robot = self.declare_robot().value
        lidars = self.declare_sensors().lidars
        self.slots = Slots(sources(lidars, self.config), time.monotonic())
        self.pipeline = SectorPipeline(self.config, self.robot, len(self.slots))
        self.inputs = [self._adapter(slot.source) for slot in self.slots]
        if not lidars and self.slots:
            self.log.warning('robot.sensors.lidars is empty: one LiDAR from input.* (deprecated)')
        self.base = self.robot.frames.base
        self._last_ok = time.monotonic()
        self._last_result: ScanResult | None = None  # the newest scans published
        for slot in self.slots:
            self.tf.static(self.base, slot.source.frame)  # start listening now
        self._front_pub = self.create_publisher(SectorScan, 'perception/sector_scan', COMMAND)
        self._safety_pub = (
            self.create_publisher(SectorScan, 'perception/safety_scan', COMMAND)
            if self.config.safety.enabled
            else None
        )
        self._markers_pub = (
            self.create_publisher(MarkerArray, 'perception/obstacles', 1)
            if self.config.publish_markers
            else None
        )
        for index, slot in enumerate(self.slots):
            self._subscribe(index, slot)
        self.depth = DepthFilter(self.config, self.robot) if self.config.depth.enabled else None
        self._depth_last = None  # (newest DepthCloud, monotonic time its cloud arrived)
        self._floor_logged = -FLOOR_LOG_SEC
        if self.depth is not None:
            self.tf.static(self.base, self.config.depth.frame)
            self.create_subscription(PointCloud2, self.config.depth.topic, self.on_depth, SENSOR)
        self.every(WATCHDOG_SEC, self._watchdog, steady=True)
        self._diagnostics_pub = self.create_publisher(DiagnosticArray, 'diagnostics', 10)
        self.every(PERIOD_SEC, self._diagnose, steady=True)
        self.log.info(
            'lidar sectors ready',
            lidars=[f'{s.source.name or "input"}:{s.source.topic}' for s in self.slots],
            front=self.pipeline.front.num_sectors,
            safety=self.pipeline.safety.num_sectors,
            base=self.base,
            depth=self.config.depth.topic if self.depth is not None else 'off',
        )

    def _adapter(self, source: Source) -> InputAdapter:
        """Return the input adapter named by the source; raise ConfigError when none is."""
        field = f'robot.sensors.lidar.{source.name}.type' if source.name else 'input.type'
        try:
            return INPUTS.create(source.type, self.config)
        except KeyError as error:
            raise ConfigError([f'{field}: {error.args[0]}']) from None

    def _announce(self):
        """Log every LiDAR whose state changed since the last call."""
        for slot in self.slots:
            if slot.take_change():
                log = self.log.info if slot.state == OK else self.log.warning
                log('LiDAR state', lidar=slot.source.name or 'input', state=slot.state,
                    reason=slot.detail, required=slot.source.required)  # fmt: skip

    def _subscribe(self, index: int, slot: Slot):
        adapter, source = self.inputs[index], slot.source
        try:
            message = adapter.message_type()
        except AdapterUnavailableError as error:
            slot.fail(UNAVAILABLE, str(error), time.monotonic())
            self.log.error(
                'input not available', type=source.type, reason=str(error), topic=source.topic,
                blocks=source.required,
            )  # fmt: skip
            return
        callback = lambda msg, i=index: self.on_input(msg, i)  # noqa: E731
        self.create_subscription(message, source.topic, callback, SENSOR, raw=adapter.raw)

    def on_input(self, msg, index: int = 0):
        """Process one message of LiDAR index (serialized bytes for a raw adapter)."""
        slot = self.slots[index]
        try:
            cloud = self.inputs[index].read(msg)
        except InputError as error:
            self.log.error('cloud dropped', reason=str(error), throttle=2.0)
            slot.fail(MALFORMED, str(error), time.monotonic())
            return
        frame_id, problem = slot.source.frame_of(cloud.frame_id)
        stamp, state, detail = slot.source.stamp_of(cloud.stamp, self._now())
        if problem or state:
            slot.fail(WRONG_FRAME if problem else state, problem or detail, time.monotonic())
            self._fuse(stamp)
            return
        self._guarded(slot, frame_id, stamp, cloud)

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
        if self.config.filter.level_source == 'tf':
            odom_base = self._odom_base(to_sec(msg.header.stamp))
            tilt = None if odom_base is None else tilt_rotation(odom_base)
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

    def _guarded(self, slot: Slot, frame_id: str, stamp: float, cloud: Cloud):
        try:
            self._process(slot, frame_id, stamp, cloud)
        except Exception:
            self.log.exception('cloud processing failed, scans BLOCKED', throttle=2.0)
            slot.fail(MALFORMED, 'internal error', time.monotonic())
            self._publish(stamp, self.pipeline.blocked('internal error'))

    def _process(self, slot: Slot, frame_id: str, stamp: float, cloud: Cloud):
        mount = self.tf.static(self.base, frame_id)
        if mount is None:
            self.log.warning(
                'waiting for the sensor mount TF', source=frame_id, target=self.base,
                error=self.tf.error, throttle=2.0,
            )  # fmt: skip
            slot.fail(NO_TF, f'no TF {self.base} <- {frame_id}', time.monotonic())
            self._fuse(stamp)
            return
        odom_base = self._odom_base(stamp)
        tilt = None if odom_base is None else tilt_rotation(odom_base)
        pose = None if odom_base is None else Pose2D.from_matrix(odom_base)
        beam = slot.source.lowest_beam_deg
        frame = Frame(cloud.xyz, mount, stamp, tilt, pose, beam, cloud.fov, cloud.planar)
        slot.accept(self.pipeline.filter(frame), time.monotonic())
        self._fuse(stamp)

    def _fuse(self, stamp: float):
        """Publish the scans of every usable LiDAR, or BLOCKED naming what is missing."""
        self.slots.refresh(time.monotonic(), self.config.input.timeout_sec)
        self._announce()
        reason = self.slots.blocked()
        if reason:
            self.log.warning('scans BLOCKED', reason=reason, throttle=2.0)
            self._publish(stamp, self.pipeline.blocked(reason))
            return
        for slot in self.slots.left_out():
            self.log.warning('optional LiDAR left out', lidar=slot.source.name,
                             reason=slot.reason(), throttle=5.0)  # fmt: skip
        sets = self.slots.sets(self.config.input.timeout_sec)
        stamp = min(s.stamp for s in sets)  # the mux's age check then bounds the oldest data
        depth = self._depth_now()
        result = self.pipeline.merge(sets, depth)
        if depth is not None and depth.reason and not result.blocked_reason:
            self.log.warning(
                'depth camera not merged: scans from the LiDAR alone',
                reason=depth.reason,
                throttle=5.0,
            )
        if result.blocked_reason:
            self.log.warning('scans BLOCKED', reason=result.blocked_reason, throttle=2.0)
        else:
            self._last_ok = time.monotonic()
        self._publish(stamp, result)

    def _odom_base(self, stamp: float):
        """Return odom <- base at the cloud stamp (or the latest fresh one), or None."""
        odom = self.robot.frames.odom
        result = self.tf.lookup(odom, self.base, to_stamp(stamp))
        if result is None:
            result = self.tf.fresh(odom, self.base, self.config.filter.tilt_max_age)
        return None if result is None else result.matrix

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _watchdog(self):
        """Publish BLOCKED scans while no usable cloud arrives (sensor or driver down)."""
        now = time.monotonic()
        self.slots.refresh(now, self.config.input.timeout_sec)
        self._announce()
        silent = now - self._last_ok
        if silent > self.config.input.timeout_sec:
            reason = self.slots.blocked() or f'no usable cloud for {silent:.1f} s'
            self.log.warning('no usable LiDAR data, scans BLOCKED', reason=reason, throttle=5.0)
            self._publish(self._now(), self.pipeline.blocked(reason))

    def _diagnose(self):
        """Publish each LiDAR's state and the scans' state on diagnostics."""
        msg = lidar_statuses(self.slots, self.get_clock().now().to_msg())
        msg.status.append(scan_status(self._last_result, self.config.safety.enabled))
        self._diagnostics_pub.publish(msg)

    def _publish(self, stamp: float, result: ScanResult):
        self._last_result = result
        header = Header(frame_id=self.base, stamp=to_stamp(stamp))
        self._front_pub.publish(sector_scan(header, self.pipeline.front, result.front))
        if self._safety_pub is not None:
            self._safety_pub.publish(sector_scan(header, self.pipeline.safety, result.safety))
        if self._markers_pub is not None:
            marker_header = Header(frame_id=self.base)  # stamp 0: RViz uses the latest TF
            self._markers_pub.publish(
                scan_markers(marker_header, self.pipeline.front, self.pipeline.safety, result)
            )


def main(args=None):
    """Run lidar_sector_node."""
    run(LidarSectorNode, args=args)


if __name__ == '__main__':
    main()
