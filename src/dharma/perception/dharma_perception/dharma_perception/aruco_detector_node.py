"""
aruco_detector_node: ArUco markers on a camera as TF frames, the drop-in for apriltag_ros.

Subscribes image (rectified, mono8 / rgb8 / bgr8 / rgba8 / bgra8) and camera_info, detects the
markers of `ids` in `dictionary` and broadcasts each as TF <camera frame> -> <frame> at the
image stamp, in the tag convention of apriltag_ros (z toward the viewer, x left, y down).
docking_node finds the dock through that frame (charging_dock by default); localization can
use the same frames. Feed it through apriltag_throttle (a few frames per second are enough).
"""

from __future__ import annotations

from sensor_msgs.msg import CameraInfo, Image

from dharma_perception.core.aruco import ArucoConfig, ArucoDetector, to_gray
from dharma_utils.ros import SENSOR, DharmaNode, run


class ArucoDetectorNode(DharmaNode):
    """Detect ArUco markers and publish them on TF."""

    def __init__(self, **kwargs):
        super().__init__('aruco_detector_node', **kwargs)
        self.config = self.declare_config(ArucoConfig)
        self.detector = ArucoDetector(self.config.value)
        self.camera: tuple | None = None  # (K, D) from camera_info
        self.seen: set[int] = set()
        self.create_subscription(CameraInfo, 'camera_info', self.on_info, SENSOR)
        self.create_subscription(Image, 'image', self.on_image, SENSOR)
        self.every(5.0, self.watchdog, steady=True)
        self.log.info(
            'aruco ready', dictionary=self.config.dictionary, ids=str(list(self.config.ids)),
            frames=','.join(self.config.frames),
        )  # fmt: skip

    def on_info(self, msg: CameraInfo):
        """Keep the intrinsics (the image is rectified: distortion as given)."""
        self.camera = (list(msg.k), list(msg.d))

    def on_image(self, msg: Image):
        """Detect markers and broadcast camera -> tag for each one in the configuration."""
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
            if marker.id not in self.seen:
                self.seen.add(marker.id)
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
