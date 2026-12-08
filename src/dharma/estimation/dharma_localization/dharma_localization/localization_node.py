"""localization_node: the REP-105 bridge and map->odom from an EKF fed by tags, operators, dock."""

from __future__ import annotations

import threading

from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from std_msgs.msg import Empty
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

from dharma_interfaces.msg import LocalizationStatus
from dharma_localization.core.carry import RESTART_ERROR
from dharma_localization.core.config import LocalizationConfig
from dharma_localization.core.estimator import MapOdomEstimator
from dharma_localization.core.localizer import Localizer
from dharma_localization.core.sources import PoseEstimateSource
from dharma_localization.utils.conversions import initial_pose, pose_msg, status_msg
from dharma_localization.utils.dock_input import dock_input
from dharma_localization.utils.markers import tag_markers
from dharma_localization.utils.odom_input import odom_input
from dharma_localization.utils.scan_input import ScanInput
from dharma_localization.utils.tag_input import TagInput
from dharma_localization.utils.tag_services import TagServices
from dharma_utils.io import expand
from dharma_utils.math import Pose2D
from dharma_utils.ros import DharmaNode, run
from dharma_utils.ros.time import to_stamp


class LocalizationNode(DharmaNode):
    """Publishes the bridge and map->odom; tags, pose estimates and scans correct it."""

    def __init__(self, **kwargs):
        super().__init__('localization_node', **kwargs)
        self.config = self.declare_config(LocalizationConfig)
        self.robot = self.declare_robot()
        cfg, frames = self.config.value, self.robot.frames
        self.map, self.odom, self.base = frames.map, frames.odom, frames.base
        self.lock = threading.RLock()
        self.localizer = Localizer(MapOdomEstimator(cfg.estimator), cfg.tag)
        self.config.on_change(self.on_config)
        self.status_pub = self.latched(LocalizationStatus, 'localization/status')
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'localization/pose', 10)
        self.markers_pub = self.latched(MarkerArray, 'localization/tag_markers')
        main, services = MutuallyExclusiveCallbackGroup(), MutuallyExclusiveCallbackGroup()
        self.odometry = odom_input(self, main)  # robot.odometry.mode
        self.tag_input = TagInput(self, cfg.tag.update_hz, main)  # polls with a tag to look for
        self.every(1.0 / cfg.publish_hz, self.tick, group=main)
        self.every(1.0, self.publish_status, group=main)
        if cfg.pose_hz > 0.0:
            self.every(1.0 / cfg.pose_hz, self.publish_pose, group=main)
        self.create_subscription(
            Empty, 'odometry/restarted', self.on_restart, 10, callback_group=main
        )
        self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self.on_pose_estimate,
                                 10, callback_group=main)  # fmt: skip
        match = cfg.scan_match
        if match.enabled and not match.cloud_topic:
            self.log.error('scan matching off: scan_match.cloud_topic is empty')
        self.scan_input = (
            ScanInput(self, match, self.odom, self.base, main)
            if match.enabled and match.cloud_topic
            else None
        )
        for name, callback in (('start', self.srv_start), ('reset', self.srv_reset),
                               ('assume_origin', self.srv_assume_origin)):  # fmt: skip
            self.create_service(Trigger, f'localization/{name}', callback, callback_group=services)
        self.tag_files = TagServices(self, services)
        self.tag_files.load(expand(cfg.tags_file))
        self.dock = dock_input(self, main)  # dock.enabled: the charging pile is a known pose
        self.publish_status()

    # ---------------------------------------------------------------- odometry and TF

    def odom_base(self, stamp=None) -> Pose2D | None:
        """Return odom->base (latest, or at stamp), or None."""
        matrix = self.odometry.odom_base(stamp)
        return None if matrix is None else Pose2D.from_matrix(matrix)

    def odom_base_matrix(self, stamp):
        """Return the 4x4 odom->base at stamp (full 3D, for recording), or None."""
        return self.odometry.odom_base(stamp)

    def tick(self):
        """Bring odometry up, follow it, publish map->odom, end recordings."""
        if self.odometry.poll() and self.config.value.assume_start_origin:
            if self.dock is not None:  # the pile decides the start
                self.dock.begin(self.now_sec())
            else:
                with self.lock:  # first start only, never after an odometry restart
                    self.send(self.localizer.assume_origin(self.now_sec()))
                self.publish_status()
        if not self.odometry.ready:
            return
        odom_base = self.odom_base()
        with self.lock:
            now = self.now_sec()
            samples = (
                self.localizer.tick(now)
                if odom_base is None
                else self.localizer.track(odom_base, now)
            )
            self.send(samples)
        if self.dock is not None:
            self.dock.tick(odom_base, now)
        self.tag_files.tick(now)

    def send(self, samples):
        """Broadcast map->odom samples (old value just before a change, then the new one)."""
        for pose, stamp in samples:
            self.tf_out.send(pose.to_matrix(), self.map, self.odom, to_stamp(stamp))

    def on_restart(self, _msg: Empty):
        """Forget map->odom and the level (dock.*: or carry the pose over a short gap)."""
        now = self.now_sec()
        if self.dock is None or not self.dock.on_restart(now):
            with self.lock:
                self.send(self.localizer.reset(now, 'odometry restarted: localize again'))
            self.log.error(RESTART_ERROR)
        self.odometry.restart()  # bridge: level again; the old bridge stays up meanwhile
        self.publish_status()

    # ---------------------------------------------------------------- sources

    def is_localized(self) -> bool:
        """Return True while map->odom is known."""
        return self.localizer.estimator.localized

    def prior(self, odom_base: Pose2D) -> Pose2D | None:
        """Return the believed map->base for an odometry pose, or None."""
        map_odom = self.localizer.estimator.map_odom
        return None if map_odom is None else map_odom @ odom_base

    def on_scan_measurement(self, measurement, odom_base: Pose2D):
        """Fuse a scan-to-map match through the gate."""
        with self.lock:
            if not self.is_localized():
                return
            result, samples = self.localizer.correct(measurement, odom_base, self.now_sec())
            self.send(samples)
        if not result.accepted:
            self.log.info('scan match ' + result.describe(), throttle=10.0)

    def on_pose_estimate(self, msg: PoseWithCovarianceStamped):
        """RViz 2D Pose Estimate: the operator sets map->base (no gate)."""
        if msg.header.frame_id and msg.header.frame_id != self.map:
            self.log.error('pose estimate ignored', frame=msg.header.frame_id, expected=self.map)
            return
        odom_base = self.odom_base()
        if odom_base is None:
            self.log.error('pose estimate ignored: odometry not ready')
            return
        pose, cov = initial_pose(msg)
        measurement = PoseEstimateSource().measure(pose, cov, self.now_sec())
        if isinstance(measurement, str):
            self.log.error('pose estimate ignored', reason=measurement)
            return
        with self.lock:
            self.send(self.localizer.localize(measurement, odom_base, self.now_sec()))
            self.explicit()
        self.log.event('pose_estimate', x=pose.x, y=pose.y, yaw=pose.yaw)
        self.publish_status()

    def explicit(self):
        """Tell the dock: an explicit localization, so no start decision and no fix this stay."""
        if self.dock is not None:
            self.dock.override()

    def on_config(self, _old, new: LocalizationConfig):
        """Apply live parameters."""
        with self.lock:
            self.localizer.configure(new.tag)
            self.localizer.estimator.config = new.estimator

    # ---------------------------------------------------------------- services

    def srv_start(self, _request, response):
        """Localize from a tag in view, explicitly (no gate: a far consistent tag relocalizes)."""
        with self.lock:
            response.success, response.message = self.tag_input.localize_now()
            if response.success:
                self.explicit()
        (self.log.info if response.success else self.log.error)(response.message)
        self.publish_status()
        return response

    def srv_reset(self, _request, response):
        """Forget map->odom; tags in view localize again (auto_localize)."""
        with self.lock:
            was = self.localizer.estimator.source or 'none'
            self.send(self.localizer.reset(self.now_sec(), 'reset: localize again'))
            if self.dock is not None:
                self.dock.end('localization reset')
        response.success, response.message = True, f'localization reset (was {was})'
        self.log.event('reset', was=was)
        self.publish_status()
        return response

    def srv_assume_origin(self, _request, response):
        """Take the current odometry frame as the map (a new map starts here)."""
        if not self.odometry.ready or self.odom_base() is None:
            response.success = False
            response.message = 'odometry not ready (URDF, odometry or leveling)'
            return response
        with self.lock:
            self.send(self.localizer.assume_origin(self.now_sec()))
            self.explicit()
        response.success, response.message = True, 'map->odom = identity: the map starts here'
        self.publish_status()
        return response

    # ---------------------------------------------------------------- outputs

    def publish_status(self):
        """Publish localization/status (latched; also once a second); stale odometry shows."""
        problem = self.odometry.problem()
        with self.lock:  # publish inside: an older state never lands after a newer one
            status = self.localizer.status(self.now_sec(), problem)
            self.status_pub.publish(status_msg(status, self.get_clock().now().to_msg(), self.map))

    def publish_pose(self):
        """Publish map->base with its covariance while localized."""
        with self.lock:
            est = self.localizer.estimator
            pose, cov = est.base_pose(), est.base_covariance()
        if pose is not None and self.odometry.ready:
            self.pose_pub.publish(pose_msg(pose, cov, self.get_clock().now().to_msg(), self.map))

    def publish_markers(self):
        """Publish the known tags (latched)."""
        tags = dict(self.localizer.declared)
        stamp = self.get_clock().now().to_msg()
        self.markers_pub.publish(tag_markers(tags, self.map, stamp))


def main(args=None):
    """Run the node; services and timers in separate threads (record_tags waits)."""
    run(LocalizationNode, threads=4, args=args)


if __name__ == '__main__':
    main()
