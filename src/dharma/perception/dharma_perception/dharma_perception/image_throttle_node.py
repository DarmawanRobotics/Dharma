"""
image_throttle_node: pass a camera stream on at a lower rate, as serialized bytes.

The fiducial detector processes every frame it receives, but localization only needs a tag pose
a few times per second. Every camera info is passed on, so each forwarded image finds the info
with its stamp (image_transport pairs them by exact time). Outputs are reliable: the detector
reads camera_info reliable and would get nothing from a best-effort publisher; best-effort
readers still receive them.
"""

from __future__ import annotations

from dataclasses import dataclass
import time

from rclpy.qos import QoSProfile
from sensor_msgs.msg import CameraInfo, Image

from dharma_utils.config import param
from dharma_utils.ros import SENSOR, DharmaNode, run


@dataclass(frozen=True)
class ThrottleConfig:
    """Forwarding rate."""

    rate_hz: float = param(
        5.0, min=0.0, max=1000.0, unit='Hz', doc='images forwarded per second (0: every image)'
    )


class ImageThrottleNode(DharmaNode):
    """Relay in/image at rate_hz and every in/camera_info to out/*, without deserializing."""

    def __init__(self, **kwargs):
        super().__init__('image_throttle_node', **kwargs)
        self.config = self.declare_config(ThrottleConfig)
        self._last = -1e9
        out = QoSProfile(depth=5)  # reliable, keep last
        self._image_pub = self.create_publisher(Image, 'out/image', out)
        self._info_pub = self.create_publisher(CameraInfo, 'out/camera_info', out)
        self.create_subscription(Image, 'in/image', self.on_image, SENSOR, raw=True)
        self.create_subscription(CameraInfo, 'in/camera_info', self.on_info, SENSOR, raw=True)

    def on_image(self, data: bytes):
        """Forward an image when the period has passed since the last one."""
        rate = self.config.rate_hz
        now = time.monotonic()
        if rate > 0.0 and now - self._last < 1.0 / rate:
            return
        self._last = now
        self._image_pub.publish(data)

    def on_info(self, data: bytes):
        """Forward every camera info (small)."""
        self._info_pub.publish(data)


def main(args=None):
    """Run image_throttle_node."""
    run(ImageThrottleNode, args=args)


if __name__ == '__main__':
    main()
