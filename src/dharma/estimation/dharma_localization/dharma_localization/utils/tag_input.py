"""Tag detections of the node: fresh camera->tag TFs turned into measurements and samples."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np
from rclpy.time import Time
from tf2_ros import TransformException

from dharma_localization.core.sources.base import Measurement
from dharma_utils.math import Pose2D
from dharma_utils.ros.convert import transform_to_matrix
from dharma_utils.ros.time import to_sec

REPEAT_LOG_SEC = 30.0  # the same tag correcting again is logged at INFO at most this often


@dataclass(frozen=True)
class Detection:
    """A fresh camera->tag transform; stamp kept as the message (exact TF lookups)."""

    frame: str
    camera: str  # the TF parent of the tag frame
    matrix: np.ndarray
    stamp_msg: object

    @property
    def stamp(self) -> float:
        """Detection time in seconds."""
        return to_sec(self.stamp_msg)


class TagInput:
    """Polls the tag frames under their camera (TF parent) and hands them to the localizer."""

    def __init__(self, node, poll_hz: float = 0.0, group=None):
        self.node = node
        self.logged = ('', -math.inf)  # (tag, time) of the last INFO about a tag correction
        self.timer = None  # the poll timer: runs only while a tag is looked for (watch, poll)
        if poll_hz > 0.0:
            self.timer = node.every(1.0 / poll_hz, self.poll, group=group)
            self.timer.cancel()

    def frames(self) -> set:
        """Return the tag frames looked for: the surveyed tags and a recording's (locked)."""
        loc = self.node.localizer
        session = loc.session
        return set(loc.tags) | (set(session.frames) if session is not None else set())

    def watch(self):
        """Start the poll when a tag is looked for: a surveyed tag, or a recording's tags."""
        # Only poll() cancels the timer, from its own callback. The services call this from
        # other callback groups, and a cancel there can come between the executor's wait and
        # its take of the timer: rclpy on Foxy then raises 'timer is canceled' outside the
        # handler's try/finally, and the node exits.
        timer = self.timer
        with self.node.lock:
            if timer is not None and timer.is_canceled() and self.frames():
                timer.reset()  # first poll a period later; the tick timer wakes the executor

    def announce(self, frame: str, auto_start: bool, now: float) -> bool:
        """Return True when a tag correction is news: a start, another tag or a quiet while."""
        last, at = self.logged
        if auto_start or frame != last or now - at >= REPEAT_LOG_SEC:
            self.logged = (frame, now)
            return True
        return False

    def detections(self, frames) -> list[Detection]:
        """Return every fresh detection among frames, each under the camera that published it."""
        max_age = self.node.config.tag.max_age_sec
        now = self.node.now_sec()
        edges = self.node.tf.edge_ages()
        out = []
        for frame in sorted(frames):
            camera = edges.get(frame, ('', 0.0))[0]
            if not camera:
                continue
            try:
                t = self.node.tf.buffer.lookup_transform(camera, frame, Time())
            except TransformException:
                continue
            if now - to_sec(t.header.stamp) <= max_age:
                m = transform_to_matrix(t.transform)
                out.append(Detection(frame, camera, m, t.header.stamp))
        return out

    def base_cam(self, camera: str):
        """Return base->camera from the URDF, or None while it is missing."""
        return self.node.tf.static(self.node.base, camera)

    def poll(self):
        """Record and fuse every fresh detection (timer); with no tag to look for, stop."""
        node, loc = self.node, self.node.localizer
        with node.lock:
            frames = self.frames()
            if not frames and self.timer is not None:
                self.timer.cancel()  # its own callback, mutually exclusive: no take pending
        if not frames:
            return  # no TF is read for tags until one is looked for again (watch)
        if not node.odometry.ready:
            return
        for seen in self.detections(frames):
            frame = seen.frame
            base_cam = self.base_cam(seen.camera)
            if base_cam is None:
                node.log.debug('tag not used', reason=f'no URDF {node.base}->{seen.camera}')
                continue
            m_odom_base = node.odom_base_matrix(Time.from_msg(seen.stamp_msg))
            if m_odom_base is None:
                continue  # odometry not there yet for this stamp: retried at the next poll
            with node.lock:
                if loc.session is not None and frame in loc.session.frames:
                    now = node.now_sec()
                    loc.record_sample(frame, m_odom_base, base_cam, seen.matrix, seen.stamp, now)
                    continue
                measurement = loc.measure_tag(frame, base_cam, seen.matrix, seen.stamp)
                if not isinstance(measurement, Measurement):
                    node.log.debug('tag not used', reason=measurement)
                    continue
                was = loc.estimator.localized
                samples = loc.on_tag(measurement, Pose2D.from_matrix(m_odom_base), node.now_sec())
                node.send(samples)
            if samples:
                news = self.announce(frame, not was, node.now_sec())
                (node.log.info if news else node.log.debug)(
                    'map->odom from a tag', tag=frame, auto_start=not was
                )
                node.publish_status()
            elif loc.rejection:
                node.log.warning(loc.rejection, throttle=5.0)

    def localize_now(self) -> tuple[bool, str]:
        """Localize explicitly from the most precise known tag in view (no gate)."""
        node, loc = self.node, self.node.localizer
        if not node.odometry.ready:
            return False, 'odometry not ready'
        if not loc.tags:
            return False, 'no tags loaded'
        best, reasons = None, []
        for seen in self.detections(loc.tags):
            frame = seen.frame
            base_cam = self.base_cam(seen.camera)
            if base_cam is None:
                reasons.append(f'{frame}: no URDF {node.base}->{seen.camera}')
                continue
            m_odom_base = node.odom_base_matrix(Time.from_msg(seen.stamp_msg))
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
            node.send(loc.localize(best[0], best[1], node.now_sec()))
        return True, f'map->odom set from {best[0].source}'
