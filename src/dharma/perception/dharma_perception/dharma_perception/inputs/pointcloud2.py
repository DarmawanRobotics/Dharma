"""pointcloud2 adapter: any sensor_msgs/PointCloud2 with float x, y, z fields."""

from __future__ import annotations

from sensor_msgs.msg import PointCloud2

from dharma_perception.inputs.base import INPUTS, Cloud, InputAdapter, InputError
from dharma_utils.ros.pointcloud import CloudError, read_xyz
from dharma_utils.ros.time import to_sec


@INPUTS.register('pointcloud2')
class PointCloud2Input(InputAdapter):
    """Reads the x, y, z fields of a PointCloud2 (finite points, no all-zero returns)."""

    def message_type(self) -> type:
        """Return sensor_msgs/PointCloud2."""
        return PointCloud2

    def read(self, msg: PointCloud2) -> Cloud:
        """Return frame, stamp and points of the cloud; raise InputError for a bad layout."""
        try:
            xyz = read_xyz(msg)
        except CloudError as error:
            raise InputError(str(error)) from error
        # Organised clouds fill missing returns with 0, 0, 0: a point at the mount, not an echo.
        xyz = xyz[(xyz != 0.0).any(axis=1)]
        return Cloud(msg.header.frame_id, to_sec(msg.header.stamp), xyz)
