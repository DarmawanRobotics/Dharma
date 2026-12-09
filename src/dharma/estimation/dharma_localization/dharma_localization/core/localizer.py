"""Localization policy: explicit sets map->odom, automatic goes through the chi-square gate."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Tuple

import numpy as np

from dharma_localization.core.config import TagConfig
from dharma_localization.core.estimator import MapOdomEstimator, State, floor_variances
from dharma_localization.core.motion import MotionCounter
from dharma_localization.core.sources.base import Measurement
from dharma_localization.core.sources.tag import TagNoise, TagSource, map_tag_from_base
from dharma_localization.core.tags import (
    RecordLimits,
    RecordSession,
    merge_tags,
    recordable,
    surveyed,
)
from dharma_localization.core.timeline import MapOdomTimeline
from dharma_utils.io import SiteTag
from dharma_utils.math import Pose2D, compose

Samples = List[Tuple[Pose2D, float]]  # a runtime alias: typing generics for Python 3.8


@dataclass(frozen=True)
class Status:
    """What localization/status reports."""

    state: State
    source: str
    sigma_xy: float
    sigma_yaw: float
    since_correction: float
    message: str


def tag_noise(cfg: TagConfig) -> TagNoise:
    """Return the tag noise model of the configuration."""
    return TagNoise(
        sigma_xy_at_1m=cfg.sigma_xy_at_1m,
        sigma_yaw_at_1m=math.radians(cfg.sigma_yaw_deg_at_1m),
        max_distance_m=cfg.max_distance_m,
        max_view_angle=math.radians(cfg.max_view_angle_deg),
    )


def record_limits(cfg: TagConfig) -> RecordLimits:
    """Return the recording limits of the configuration."""
    return RecordLimits(
        cfg.record_min_samples,
        cfg.record_max_std_m,
        math.radians(cfg.record_max_std_deg),
        cfg.max_distance_m,
    )


class Localizer:
    """The estimator, its odometry input, the tags and the TF timeline of map->odom."""

    def __init__(self, estimator: MapOdomEstimator, tag_config: TagConfig | None = None):
        self.estimator = estimator
        cfg = estimator.config
        self.motion = MotionCounter(cfg.motion_step_m, math.radians(cfg.motion_step_deg))
        self.timeline = MapOdomTimeline()
        self.tag_config = tag_config or TagConfig()
        self.declared: dict[str, SiteTag] = {}  # every tag of the file, surveyed or not
        self.tags: dict[str, np.ndarray] = {}  # map->tag of the surveyed ones
        self.last_fused: dict[str, float] = {}
        self.session: RecordSession | None = None
        self.recorded: dict = {}  # frame -> TagAverage saved by the last recording
        self.session_epoch = 0
        self.epoch = 0
        self.message = 'not localized'
        self.rejection = ''  # why the gate refused the tag of the last on_tag ('' when it did not)

    def set_tags(self, declared: dict[str, SiteTag]):
        """Use the tags of a tags file: all are recorded, the surveyed ones localize."""
        self.declared = dict(declared)
        self.tags = surveyed(self.declared)

    def configure(self, tag_config: TagConfig):
        """Apply a new tag configuration (live parameters)."""
        self.tag_config = tag_config

    def track(self, odom_base: Pose2D, now: float) -> Samples:
        """Follow odometry (uncertainty grows with motion); return the periodic TF sample."""
        distance, rotation = self.motion.update(odom_base)
        self.estimator.predict(odom_base, distance, rotation)
        return self.tick(now)

    def tick(self, now: float) -> Samples:
        """Return the periodic TF sample of map->odom (identity while not localized)."""
        if self.timeline.current is None:
            self.timeline.current = Pose2D()
        return self.timeline.tick(now)

    def localize(
        self, measurement: Measurement, odom_base: Pose2D, now: float, message: str = ''
    ) -> Samples:
        """Set map->odom from a trusted measurement (no gate)."""
        self.estimator.set(measurement, odom_base)
        self.epoch += 1
        self.message = message or f'localized from {measurement.source}'
        return self.timeline.change(self.estimator.map_odom, now)

    def correct(self, measurement: Measurement, odom_base: Pose2D, now: float):
        """Fuse a measurement through the gate; return (Update, TF samples)."""
        result = self.estimator.update(measurement, odom_base)
        if not result.accepted:
            self.message = f'{measurement.source} {result.describe()}'
            return result, []
        self.message = f'corrected from {measurement.source}'
        return result, self.timeline.change(self.estimator.map_odom, now)

    def assume_origin(self, now: float) -> Samples:
        """Take odom as the map: map->odom = identity, well known."""
        cov = np.diag(floor_variances(self.estimator.config))
        odom_base = self.estimator.odom_base
        return self.localize(Measurement(odom_base, cov, now, 'origin'), odom_base, now)

    def origin_at_robot(self, odom_base: Pose2D, now: float, message: str = '') -> Samples:
        """Start the map at the robot on its pile: map->base = identity (source dock_origin)."""
        self.estimator.odom_base = odom_base
        cov = np.diag(floor_variances(self.estimator.config))
        origin = Measurement(Pose2D(), cov, now, 'dock_origin')  # not 'origin': map = odom
        return self.localize(origin, odom_base, now, message)

    def carry_over(
        self, measurement: Measurement, odom_first: Pose2D, now: float, message: str = ''
    ) -> Samples:
        """Keep the pose over an odometry restart: map->odom from it and the new odometry."""
        self.motion.reset()  # the jump to the new odometry is no motion
        self.last_fused.clear()
        self.estimator.odom_base = odom_first
        return self.localize(measurement, odom_first, now, message)

    def reset(self, now: float, reason: str) -> Samples:
        """Forget map->odom (published as identity while not localized)."""
        self.estimator.reset()
        self.motion.reset()
        self.epoch += 1
        self.last_fused.clear()
        self.message = reason
        return self.timeline.change(Pose2D(), now)

    def measure_tag(
        self, frame: str, m_base_cam: np.ndarray, m_cam_tag: np.ndarray, stamp: float
    ) -> Measurement | str:
        """Return the map->base measurement of a known tag in view, or why not."""
        if frame not in self.tags:
            return f'{frame} is not in the tags file'
        return TagSource(tag_noise(self.tag_config)).measure(
            frame, self.tags[frame], m_base_cam, m_cam_tag, stamp
        )

    def on_tag(self, measurement: Measurement, odom_base: Pose2D, now: float) -> Samples:
        """Use a tag in view automatically: localize while NONE, else correct through the gate."""
        self.rejection = ''
        frame = measurement.source.split(':', 1)[-1]
        if self.session is not None and frame in self.session.frames:
            return []  # never correct from a tag while recording it
        last = self.last_fused.get(frame, -math.inf)
        if measurement.stamp - last < max(self.tag_config.min_interval_sec, 1e-9):
            return []
        self.last_fused[frame] = measurement.stamp
        if not self.estimator.localized:
            if not self.tag_config.auto_localize:
                return []
            return self.localize(measurement, odom_base, now)
        if not self.tag_config.auto_correct:
            return []
        result, samples = self.correct(measurement, odom_base, now)
        if not result.accepted:
            self.rejection = self.message
        return samples

    def start_record(self, now: float, frame: str = '', wait: float | None = None) -> str:
        """Start recording the declared tags (frame: that one, waited for); return why not."""
        # the wait for frame is record_wait_sec, or wait when that is shorter
        if self.session is not None:
            return 'already recording'
        if frame and frame not in self.declared:
            return f'{frame} is not declared in the tags file'
        allowed, reason = recordable(
            self.estimator.state is State.LOCALIZED,
            self.estimator.contributors,
            (frame,) if frame else tuple(sorted(self.declared)),
        )
        if reason:
            return reason
        cfg, limits = self.tag_config, record_limits(self.tag_config)
        if frame:  # the window starts at its first detection, at most record_wait_sec from now
            wait = cfg.record_wait_sec if wait is None else min(wait, cfg.record_wait_sec)
            self.session = RecordSession(
                allowed, now + wait, limits, window_sec=cfg.record_duration_sec, wait_sec=wait
            )
        else:
            self.session = RecordSession(allowed, now + cfg.record_duration_sec, limits)
        self.session.held = {f: self.declared[f] for f in allowed}  # the file must still say so
        self.session_epoch = self.epoch
        return ''

    def record_sample(
        self,
        frame: str,
        m_odom_base: np.ndarray,
        m_base_cam: np.ndarray,
        m_cam_tag: np.ndarray,
        stamp: float,
        now: float = -math.inf,
    ):
        """Add the map pose of a detection to the running recording (full 3D chain)."""
        if self.session is None or not self.estimator.localized:
            return
        if np.linalg.norm(m_cam_tag[:3, 3]) > self.tag_config.max_distance_m:
            return  # far detections are too noisy to become site anchors
        m_map_base = compose(self.estimator.map_odom.to_matrix(), m_odom_base)
        self.session.add(frame, map_tag_from_base(m_map_base, m_base_cam, m_cam_tag), stamp, now)

    def finish_record(self, path: str) -> tuple[bool, str]:
        """End the recording; merge the good tags into path; return (success, message)."""
        session, self.session = self.session, None
        self.recorded = {}
        if session is None:
            return False, 'not recording'
        if self.epoch != self.session_epoch or not self.estimator.localized:
            return False, 'localization changed while recording, nothing saved'
        good, lines = session.result()
        if not good:
            return False, ('' if session.window_sec else 'no tag recorded: ') + '; '.join(lines)
        if not path:
            return False, 'no tags file active: call localization/load_tags first'
        return self._save(path, session, good, lines)

    def _save(self, path: str, session: RecordSession, good: dict, lines: list) -> tuple:
        """Write the good tags still in the file as recorded; return (success, message)."""
        merged, error, left = merge_tags(path, good, session.held)
        if error:
            return False, error
        self.set_tags(merged)
        self.recorded = {f: a for f, a in session.averages.items() if f not in left}
        gone = [f'{f} not saved: deleted or changed in the tags file meanwhile' for f in left]
        if not self.recorded:
            return False, '; '.join(gone)
        return True, f'saved {len(self.recorded)} tag(s) to {path}\n' + '\n'.join(lines + gone)

    def status(self, now: float, odometry: str = '') -> Status:
        """Return the status; an odometry problem becomes the message and makes it UNCERTAIN."""
        est, message = self.estimator, odometry or self.message
        if not est.localized:
            return Status(State.NONE, '', math.inf, math.inf, math.inf, message)
        since = max(0.0, now - est.corrected_at)
        state = State.UNCERTAIN if odometry else est.state
        return Status(state, est.source, est.sigma_xy, est.sigma_yaw, since, message)
