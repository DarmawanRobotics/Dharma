"""One slot per LiDAR: its description, state and newest obstacle set; what blocks (pure)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.stage import BLIND_PREFIX, Filtered
from dharma_utils.robot import Lidar

OK = 'OK'
WAITING = 'WAITING'  # no cloud yet
MISSING = 'MISSING'  # silent for input.timeout_sec
LATE = 'LATE'  # header stamp older than input.max_age_sec
CLOCK = 'CLOCK'  # header stamp ahead of the clock
WRONG_FRAME = 'WRONG_FRAME'  # frame_policy check: the header names another frame
NO_TF = 'NO_TF'  # no mount TF, or no odom -> base for the leveling
BLIND = 'BLIND'  # too few points
MALFORMED = 'MALFORMED'  # the message gives no cloud
UNAVAILABLE = 'UNAVAILABLE'  # the adapter's message package is not installed
FUTURE_SEC = 0.1  # a header stamp further ahead of the clock than this is CLOCK
LEGACY_TYPES = {'livox': 'livox_custom'}  # input.type values from before the adapters
NO_LIDAR = 'no LiDAR described (robot.sensors.lidars is empty and input.type is empty)'


@dataclass(frozen=True)
class Source:
    """Where one LiDAR's clouds come from and how their frame and stamp are trusted."""

    name: str  # '': the one LiDAR of the old input.* parameters
    topic: str
    type: str
    frame: str
    frame_policy: str = 'check'  # check, override; header: the old input.* (header wins)
    stamp: str = 'header'  # header, arrival
    required: bool = True
    lowest_beam_deg: float | None = None  # None: memory.lower_fov_deg
    max_age: float | None = None  # header stamps older than this are LATE; None: not checked

    @staticmethod
    def described(name: str, lidar: Lidar, max_age: float) -> Source:
        """Return the source of a LiDAR of robot.sensors."""
        return Source(
            name, lidar.topic, LEGACY_TYPES.get(lidar.type, lidar.type), lidar.frame,
            lidar.frame_policy, lidar.stamp, lidar.required, lidar.lowest_beam_deg, max_age,
        )  # fmt: skip

    def frame_of(self, header_frame: str) -> tuple[str, str]:
        """Return the frame of a cloud and, when the policy rejects it, why."""
        if self.frame_policy == 'override' or not header_frame:
            return self.frame, ''
        if self.frame_policy == 'check' and header_frame != self.frame:
            return header_frame, f'header frame {header_frame!r}, described {self.frame!r}'
        return header_frame, ''

    def stamp_of(self, header_stamp: float, now: float) -> tuple[float, str, str]:
        """Return the stamp to use, and a state with its detail when the stamp is not usable."""
        if self.stamp == 'arrival':
            return now, '', ''
        if self.max_age is None:
            return header_stamp, '', ''
        age = now - header_stamp
        if age > self.max_age:
            return (
                header_stamp,
                LATE,
                f'stamp {age:.2f} s old (input.max_age_sec {self.max_age:g})',
            )
        if -age > FUTURE_SEC:
            return header_stamp, CLOCK, f'stamp {-age:.2f} s ahead of the clock'
        return header_stamp, '', ''


def sources(lidars: Sequence[tuple[str, Lidar]], config: PerceptionConfig) -> list[Source]:
    """Return the described LiDARs, else the one LiDAR of input.* (none when input.type is '')."""
    if lidars:
        return [Source.described(n, lidar, config.input.max_age_sec) for n, lidar in lidars]
    cfg = config.input
    if not cfg.type:
        return []
    kind = LEGACY_TYPES.get(cfg.type, cfg.type)
    topic = cfg.livox_topic if kind == 'livox_custom' else cfg.pointcloud_topic
    return [Source('', topic, kind, cfg.frame, frame_policy='header')]


class Slot:
    """The state and newest usable obstacle set of one LiDAR."""

    def __init__(self, source: Source, now: float):
        self.source = source
        self.state = WAITING
        self.detail = 'no cloud yet'
        self.filtered: Filtered | None = None
        self.heard = now  # monotonic time of the last message (or of the start)
        self._changed = False

    @property
    def usable(self) -> bool:
        """True when the newest cloud gave obstacle points."""
        return self.state == OK and self.filtered is not None

    def accept(self, filtered: Filtered, now: float):
        """Keep the filtered set of a new cloud; a set with a reason makes the slot unusable."""
        self.heard = now
        if not filtered.reason:
            self._set(OK, '', filtered)
            return
        state = BLIND if filtered.reason.startswith(BLIND_PREFIX) else NO_TF
        self._set(state, filtered.reason, None)

    def fail(self, state: str, detail: str, now: float):
        """Mark a message that arrived but gave nothing usable (state and why)."""
        self.heard = now
        self._set(state, detail, None)

    def refresh(self, now: float, timeout: float):
        """MISSING when no message came for timeout seconds (UNAVAILABLE stays)."""
        silent = now - self.heard
        if self.state != UNAVAILABLE and silent > timeout:
            self._set(MISSING, f'no cloud for {silent:.1f} s', None)

    def reason(self) -> str:
        """Why the slot is not usable, naming the LiDAR (the input.* one: the detail alone)."""
        if not self.source.name:
            return self.detail
        return f'lidar {self.source.name}: {self.state} ({self.detail})'

    def level(self) -> str:
        """Return the diagnostic level: ok when usable, else error if required, warn if not."""
        if self.usable:
            return 'ok'
        return 'error' if self.source.required else 'warn'

    def take_change(self) -> bool:
        """Return True once after each change of state."""
        changed, self._changed = self._changed, False
        return changed

    def _set(self, state: str, detail: str, filtered: Filtered | None):
        self._changed = self._changed or state != self.state
        self.state, self.detail, self.filtered = state, detail, filtered


class Slots(list):
    """Every LiDAR's slot, in the order of the description."""

    def __init__(self, found: Sequence[Source], now: float):
        super().__init__(Slot(s, now) for s in found)

    def refresh(self, now: float, timeout: float):
        """Mark the silent LiDARs MISSING."""
        for slot in self:
            slot.refresh(now, timeout)

    def blocked(self) -> str:
        """Return why every sector is BLOCKED (a required LiDAR not usable, none usable)."""
        if not self:
            return NO_LIDAR
        reasons = [s.reason() for s in self if s.source.required and not s.usable]
        if reasons:
            return '; '.join(reasons)
        if not any(s.usable for s in self):
            return 'no usable LiDAR: ' + '; '.join(s.reason() for s in self)
        return ''

    def left_out(self) -> list[Slot]:
        """Return the optional LiDARs that are not usable."""
        return [s for s in self if not s.source.required and not s.usable]

    def sets(self, max_gap: float) -> list[Filtered]:
        """Return the usable sets; an optional one older than the newest by max_gap is left out."""
        found = [s for s in self if s.usable]
        if not found:
            return []
        newest = max(s.filtered.stamp for s in found)
        return [
            s.filtered for s in found if s.source.required or newest - s.filtered.stamp <= max_gap
        ]
