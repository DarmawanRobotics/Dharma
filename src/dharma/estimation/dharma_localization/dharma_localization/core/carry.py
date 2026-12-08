"""Keeping the pose across a short odometry restart: the gaps of the odometry, judged."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math

import numpy as np

from dharma_localization.core.config import DockConfig
from dharma_localization.core.sources.base import Measurement
from dharma_utils.math import Pose2D

MIN_GAP_SEC = 0.5  # a shorter silence of the odometry is jitter, not a restart
RESTART_WAIT_SEC = 5.0  # a gap closed this long before the restart counts; an open one waits
SPEED_WINDOW_SEC = 0.5  # the speed and turn rate of a sample: over this window
GAP_KEEP_SEC = 15.0  # closed gaps are forgotten after this
RESTART_ERROR = 'odometry restarted, map->odom invalid: show a tag or set a pose estimate'


@dataclass(frozen=True)
class Sample:
    """One fresh tick: odom->base, map->base with its covariance, how fast the robot moved."""

    t: float
    odom_base: Pose2D
    base: Pose2D | None  # None: not localized
    cov: np.ndarray | None
    speed: float = 0.0  # m/s over SPEED_WINDOW_SEC
    turn: float = 0.0  # deg/s over SPEED_WINDOW_SEC


@dataclass(frozen=True)
class Gap:
    """A silence of the odometry: the last fresh sample before it and the odometry after it."""

    before: Sample
    t: float  # the first fresh tick after the silence
    after: Pose2D  # its odom->base: the new odometry where the old one left the robot

    @property
    def sec(self) -> float:
        """Return the length of the gap."""
        return self.t - self.before.t


@dataclass(frozen=True)
class Carry:
    """What an odometry restart does with the pose: carry it, wait for the odometry, or not."""

    gap: Gap | None = None
    refusal: str = ''
    wait: bool = False  # the odometry has not resumed: decided at its first fresh tick

    @property
    def carried(self) -> bool:
        """Return True when the pose is carried over the gap."""
        return self.gap is not None and not self.refusal and not self.wait

    def measurement(self, now: float, cfg: DockConfig) -> Measurement:
        """Return map->base before the gap, its covariance grown by the carry sigmas."""
        before = self.gap.before
        xy, yaw = cfg.carry_sigma_xy**2, math.radians(cfg.carry_sigma_yaw_deg) ** 2
        return Measurement(before.base, before.cov + np.diag([xy, xy, yaw]), now, 'carried_over')

    def message(self) -> str:
        """Return the status message of the restart."""
        if self.carried:
            gap = f'gap {self.gap.sec:.1f} s'
            return f'pose carried over an odometry restart ({gap}): dock to re-anchor'
        if self.wait:
            return 'odometry restarted: carrying the pose over'
        return f'odometry restarted: localize again (not carried over: {self.refusal})'


def judge(gap: Gap, cfg: DockConfig) -> Carry:
    """Carry over a gap when the robot was localized, still enough and the gap short."""
    before, max_gap = gap.before, cfg.carry_max_gap_sec
    if before.base is None or before.cov is None:
        return Carry(gap, 'not localized before the restart')
    if gap.sec > max_gap:
        why = f'odometry gap {gap.sec:.1f} s is longer than dock.carry_max_gap_sec ({max_gap:g} s)'
        return Carry(gap, why)
    if before.speed > cfg.carry_max_speed:
        return Carry(gap, f'moving {before.speed:.2f} m/s at the restart')
    if before.turn > cfg.carry_max_turn_deg_s:
        return Carry(gap, f'turning {before.turn:.0f} deg/s at the restart')
    return Carry(gap)


class CarryOver:
    """Follows the odometry tick by tick to know, at a restart, the gap and the pose before it."""

    def __init__(self):
        self.recent: deque = deque()  # (t, odom->base) of the last SPEED_WINDOW_SEC
        self.last: Sample | None = None  # the last fresh tick
        self.open: Sample | None = None  # the last fresh tick before the current silence
        self.gaps: list[Gap] = []  # closed in the last GAP_KEEP_SEC
        self.waiting: float | None = None  # a restart that waits for the odometry, since

    def feed(self, now: float, odom_base: Pose2D | None, base: Pose2D | None, cov,
             cfg: DockConfig, stamp: float | None = None) -> Carry | None:  # fmt: skip
        """Follow a tick (None: stale; stamp: its odometry's); return a waiting restart decided."""
        if odom_base is None:
            if self.open is None and self.last is not None:
                self.open = self.last
            return self.expire(now)
        t = now if stamp is None else stamp
        closed = None
        if self.open is not None:
            closed = Gap(self.open, t, odom_base)
            self.gaps.append(closed)
            self.open = None
            self.recent.clear()  # no speed across a silence
        self.gaps = [g for g in self.gaps if now - g.t <= GAP_KEEP_SEC]
        speed, turn = self.motion(t, odom_base)
        self.last = Sample(t, odom_base, base, cov, speed, turn)
        if self.waiting is None or closed is None:
            return self.expire(now)
        self.waiting = None
        if closed.sec < MIN_GAP_SEC:
            return Carry(closed, 'no odometry gap before the restart')
        return judge(closed, cfg)

    def motion(self, now: float, odom_base: Pose2D) -> tuple[float, float]:
        """Return the speed (m/s) and turn rate (deg/s) over the last SPEED_WINDOW_SEC."""
        if self.recent and now <= self.recent[-1][0]:  # no new odometry since the last tick
            return (self.last.speed, self.last.turn) if self.last else (0.0, 0.0)
        self.recent.append((now, odom_base))
        while len(self.recent) > 1 and self.recent[1][0] <= now - SPEED_WINDOW_SEC:
            self.recent.popleft()
        then, old = self.recent[0]
        if now - then <= 0.0:
            return 0.0, 0.0
        moved = old.between(odom_base)
        dt = now - then
        return math.hypot(moved.x, moved.y) / dt, math.degrees(abs(moved.yaw)) / dt

    def expire(self, now: float) -> Carry | None:
        """Return the refusal of a restart whose odometry did not resume in time."""
        if self.waiting is None or now - self.waiting <= RESTART_WAIT_SEC:
            return None
        self.waiting = None
        return Carry(refusal=f'the odometry did not resume within {RESTART_WAIT_SEC:g} s')

    def on_restart(self, now: float, cfg: DockConfig) -> Carry:
        """Decide a restart: the longest recent gap, or wait for an open one."""
        recent = [g for g in self.gaps if g.sec >= MIN_GAP_SEC and now - g.t <= RESTART_WAIT_SEC]
        if recent:
            return judge(max(recent, key=lambda g: g.sec), cfg)
        if self.open is not None:
            self.waiting = now
            return Carry(wait=True)
        return Carry(refusal='no odometry gap before the restart')
