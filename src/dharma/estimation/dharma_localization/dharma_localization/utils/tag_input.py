"""Tag detections of the node: fresh camera->tag TFs turned into measurements and samples."""

from rclpy.time import Time

from dharma_localization.core.sources.base import Measurement
from dharma_utils.math import Pose2D
from dharma_utils.ros import TfResult


def at(stamp: float) -> Time:
    """Return a TF lookup time of seconds."""
    return Time(nanoseconds=round(stamp * 1e9))


class TagInput:
    """Polls the detector's tag frames under the camera and hands them to the localizer."""

    def __init__(self, node, camera_frame: str):
        self.node = node
        self.camera = camera_frame

    def detections(self, frames) -> list[tuple[str, TfResult]]:
        """Return (frame, camera->tag) of every fresh detection among frames."""
        max_age = self.node.config.tag.max_age_sec
        out = []
        for frame in sorted(frames):
            seen = self.node.tf.fresh(self.camera, frame, max_age)
            if seen is not None:
                out.append((frame, seen))
        return out

    def _context(self):
        node = self.node
        if node.bridge is None:
            return None
        return node.tf.static(node.base, self.camera)

    def poll(self):
        """Record and fuse every fresh detection (timer)."""
        node, loc = self.node, self.node.localizer
        base_cam = self._context()
        if base_cam is None:
            return
        session = loc.session
        frames = set(loc.tags) | (set(session.frames) if session is not None else set())
        for frame, seen in self.detections(frames):
            m_odom_base = node.odom_base_matrix(at(seen.stamp))
            if m_odom_base is None:
                continue  # odometry not there yet for this stamp: retried at the next poll
            with node.lock:
                if loc.session is not None and frame in loc.session.frames:
                    loc.record_sample(frame, m_odom_base, base_cam, seen.matrix, seen.stamp)
                    continue
                measurement = loc.measure_tag(frame, base_cam, seen.matrix, seen.stamp)
                if not isinstance(measurement, Measurement):
                    node.log.debug('tag not used', reason=measurement)
                    continue
                was = loc.estimator.localized
                samples = loc.on_tag(measurement, Pose2D.from_matrix(m_odom_base), node.now())
                node.send(samples)
            if samples:
                node.log.info('map->odom from a tag', tag=frame, auto_start=not was)
                node.publish_status()
            elif 'rejected' in loc.message:
                node.log.warning(loc.message, throttle=5.0)

    def localize_now(self) -> tuple[bool, str]:
        """Localize explicitly from the most precise known tag in view (no gate)."""
        node, loc = self.node, self.node.localizer
        base_cam = self._context()
        if base_cam is None:
            return False, f'frame bridge or URDF {node.base}->{self.camera} not ready'
        if not loc.tags:
            return False, 'no tags loaded'
        best, reasons = None, []
        for frame, seen in self.detections(loc.tags):
            m_odom_base = node.odom_base_matrix(at(seen.stamp))
            if m_odom_base is None:
                reasons.append(f'{frame}: no odometry at the detection time')
                continue
            m = loc.measure_tag(frame, base_cam, seen.matrix, seen.stamp)
            if not isinstance(m, Measurement):
                reasons.append(m)
            elif best is None or m.covariance.trace() < best[0].covariance.trace():
                best = (m, Pose2D.from_matrix(m_odom_base))
        if best is None:
            seen = '; '.join(reasons) or f'none of {sorted(loc.tags)} in view'
            return False, f'no usable tag: {seen}'
        with node.lock:
            node.send(loc.localize(best[0], best[1], node.now()))
        return True, f'map->odom set from {best[0].source}'
