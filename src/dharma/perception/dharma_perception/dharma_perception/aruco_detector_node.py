"""aruco_detector_node: the active site's markers on a camera as TF frames, like apriltag_ros."""

from __future__ import annotations

from sensor_msgs.msg import CameraInfo, Image

from dharma_interfaces.msg import SiteTags
from dharma_perception.core.aruco import ArucoConfig, ArucoDetector, to_gray
from dharma_utils.io.sites import SiteTag
from dharma_utils.ros import LATCHED, SENSOR, DharmaNode, run


class ArucoDetectorNode(DharmaNode):
    """Detect the markers declared on site/tags and publish them on TF."""

    def __init__(self, **kwargs):
        super().__init__('aruco_detector_node', **kwargs)
        self.config = self.declare_config(ArucoConfig)
        self.detector = ArucoDetector(self.config.value)
        self.camera: tuple | None = None  # (K, D) from camera_info
        self.seen: set[str] = set()
        self._told_no_tags = False
        self.create_subscription(SiteTags, 'site/tags', self.on_tags, LATCHED)
        self.create_subscription(CameraInfo, 'camera_info', self.on_info, SENSOR)
        self.create_subscription(Image, 'image', self.on_image, SENSOR)
        self.every(5.0, self.watchdog, steady=True)
        self.log.info('aruco ready, waiting for site/tags')

    def on_tags(self, msg: SiteTags):
        """Replace the marker table with the tags the active site declares."""
        tags = [SiteTag(t.frame, int(t.id), t.family, float(t.size), t.role) for t in msg.tags]
        skipped = self.detector.set_tags(tags)
        self.seen.clear()
        for reason in skipped:
            self.log.warning('tag skipped', site=msg.site, reason=reason)
        self.log.info('site tags', site=msg.site, frames=','.join(self.detector.frames) or '-')

    def on_info(self, msg: CameraInfo):
        """Keep the intrinsics (the image is rectified: distortion as given)."""
        self.camera = (list(msg.k), list(msg.d))

    def on_image(self, msg: Image):
        """Detect markers and broadcast camera -> tag for each one the site declares."""
        if not self.detector.has_tags:
            if not self._told_no_tags:
                self._told_no_tags = True
                self.log.warning('no site/tags yet: no markers to detect')
            return
        if self.camera is None:
            self.log.warning('no camera_info yet', throttle=10.0)
            return
        try:
            gray = to_gray(msg.data, msg.width, msg.height, msg.step, msg.encoding)
        except ValueError as error:
            self.log.error('image refused', error=str(error), throttle=10.0)
            return
        frame = msg.header.frame_id
        for marker in self.detector.detect(gray, *self.camera):
            self.tf_out.send(marker.matrix, frame, marker.frame, msg.header.stamp)
            if marker.frame not in self.seen:
                self.seen.add(marker.frame)
                self.log.info('marker seen', id=marker.id, frame=marker.frame)

    def watchdog(self):
        """Warn while no camera_info arrives."""
        if self.camera is None:
            self.log.warning('no camera_info: markers cannot be located', throttle=30.0)


def main(args=None):
    """Run aruco_detector_node."""
    run(ArucoDetectorNode, args=args)


if __name__ == '__main__':
    main()
