"""route_recorder_node: teach a route by driving it, saved as a CSV route of the site."""

from __future__ import annotations

from datetime import datetime

from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger

from dharma_interfaces.msg import LocalizationStatus, SiteStatus
from dharma_interfaces.srv import MarkStopPoint
from dharma_mapping.core.config import RecorderConfig
from dharma_mapping.core.routes import RouteRecorder
from dharma_mapping.core.session import LocState
from dharma_mapping.utils.conversions import localization
from dharma_utils.math import Pose2D
from dharma_utils.ros import EVENTS, LATCHED, SENSOR_LATEST, DharmaNode, run
from dharma_utils.ros.convert import pose_to_pose2d
from dharma_utils.ros.tf import FUTURE_TOLERANCE
from dharma_utils.ros.time import to_sec

POSE_TOPIC = 'localization/pose'
NO_POSE_WARN_SEC = 1.0  # recording this long without a pose: say why (localization pose_hz 0?)


class RouteRecorderNode(DharmaNode):
    """Record the localized robot path into the active site's routes."""

    def __init__(self, **kwargs):
        super().__init__('route_recorder_node', **kwargs)
        live = self.declare_config(RecorderConfig)
        self.frames = self.declare_robot().value.frames
        self.recorder = RouteRecorder(live.value)
        live.on_change(self._on_config)
        self.site = ''
        self.localized = False
        self._pose_sub = None  # localization/pose, subscribed only while recording
        self._newest: tuple[Pose2D, float] | None = None  # (map->base, its stamp)
        self._listening_since = 0.0
        self._saved_pub = self.create_publisher(String, 'route/saved', EVENTS)
        self.create_subscription(SiteStatus, 'site/status', self._on_site, LATCHED)
        self.create_subscription(
            LocalizationStatus, 'localization/status', self._on_localization, LATCHED
        )
        self.create_service(Trigger, 'route/start', self._on_start)
        self.create_service(Trigger, 'route/stop', self._on_stop)
        self.create_service(MarkStopPoint, 'route/mark_stop_point', self._on_mark)
        self.every(1.0 / live.value.record_rate_hz, self._tick)
        self.add_shutdown_hook(self._save_on_shutdown)
        self.log.info('route recorder ready', sites_dir=live.value.sites_dir)

    def _on_config(self, _old: RecorderConfig, new: RecorderConfig):
        self.recorder.config = new

    def _listen(self, on: bool):
        """Subscribe localization/pose only while recording: no TF listener, nothing idle."""
        if on and self._pose_sub is None:
            self._listening_since = self.now_sec()
            self._pose_sub = self.create_subscription(
                PoseWithCovarianceStamped, POSE_TOPIC, self._on_pose, SENSOR_LATEST
            )
        elif not on and self._pose_sub is not None:
            self.destroy_subscription(self._pose_sub)
            self._pose_sub, self._newest = None, None

    def _on_pose(self, msg: PoseWithCovarianceStamped):
        """Keep the newest map->base of localization."""
        if msg.header.frame_id and msg.header.frame_id != self.frames.map:
            self.log.warning('pose ignored: not in the map frame', frame=msg.header.frame_id,
                             map=self.frames.map, throttle=5.0)  # fmt: skip
            return
        self._newest = (pose_to_pose2d(msg.pose.pose), to_sec(msg.header.stamp))

    def _pose(self) -> Pose2D | None:
        """Return the newest map->base of localization when fresh (recording only), or None."""
        if self._pose_sub is None:
            return None
        now = self.now_sec()
        if self._newest is None:
            if now - self._listening_since > NO_POSE_WARN_SEC:
                self.log.warning(f'no {POSE_TOPIC} (localization_node pose_hz 0?)', throttle=5.0)
            return None
        pose, stamp = self._newest
        age = now - stamp
        if not -FUTURE_TOLERANCE <= age <= self.recorder.config.max_tf_age_sec:
            self.log.warning(f'{POSE_TOPIC} not fresh', age_sec=round(age, 2), throttle=5.0)
            return None
        return pose

    def _on_site(self, msg: SiteStatus):
        self.site = msg.site
        message = self.recorder.on_site(msg.site, self.now_sec())
        self._listen(self.recorder.active)
        if message:
            self.log.warning(message)

    def _on_localization(self, msg: LocalizationStatus):
        self.localized = localization(msg).state is LocState.LOCALIZED

    def _tick(self):
        """Sample the pose while recording and write the file every flush_sec."""
        self._listen(self.recorder.active)
        if not self.recorder.active:
            return
        self.recorder.sample(self._pose() if self.localized else None, self.localized)
        try:
            self.recorder.flush(self.now_sec())
        except OSError as error:
            _, message, _ = self.recorder.stop(self.now_sec())
            self._listen(False)
            self.log.error(
                'recording ended: route file not writable', error=str(error), result=message
            )

    def _on_start(self, _request, response):
        """Service: start recording a route into the active site."""
        now = self.now_sec()
        ok, message = self.recorder.start(self.site, self.localized, datetime.now(), now)
        self._listen(self.recorder.active)  # the first pose comes within 1 / pose_hz
        response.success, response.message = ok, message
        (self.log.info if ok else self.log.warning)(f'route/start: {message}')
        return response

    def _on_stop(self, _request, response):
        """Service: stop recording and save the route (route/saved announces it)."""
        ok, message, path = self.recorder.stop(self.now_sec())
        self._listen(False)
        if ok:
            self._saved_pub.publish(String(data=path))
        response.success, response.message = ok, message
        (self.log.info if ok else self.log.warning)(f'route/stop: {message}')
        return response

    def _on_mark(self, request, response):
        """Service: the current pose becomes a stop point waiting dwell_sec."""
        pose = self._pose() if self.localized else None
        try:
            ok, message = self.recorder.mark_stop(
                pose, self.localized, float(request.dwell_sec), self.now_sec()
            )
        except OSError as error:
            ok, message = False, f'stop point kept in memory, file not written: {error}'
        response.success, response.message = ok, message
        (self.log.info if ok else self.log.warning)(f'route/mark_stop_point: {message}')
        return response

    def _save_on_shutdown(self):
        if self.recorder.active:
            ok, message, _ = self.recorder.stop(self.now_sec())
            self.log.warning('shutdown while recording', saved=ok, result=message)


def main(args=None):
    """Run route_recorder_node."""
    run(RouteRecorderNode, args=args, events=True)


if __name__ == '__main__':
    main()
