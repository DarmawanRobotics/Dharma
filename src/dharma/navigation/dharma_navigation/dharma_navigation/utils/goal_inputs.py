"""What planner_node holds only around goals: the safety scan, the monitor timer and TF."""

from __future__ import annotations

from contextlib import contextmanager
import threading

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

from dharma_interfaces.msg import SectorScan
from dharma_utils.ros import SENSOR_LATEST
from dharma_utils.ros.time import monotonic

IDLE_SEC = 10.0
"""Seconds after the last goal (and plan) before the planner drops the safety scan and /tf."""


class GoalInputs:
    """Subscribe the safety scan and run the monitor for a goal; let them and TF go when idle."""

    def __init__(self, node, on_scan, monitor):
        self.node, self.on_scan = node, on_scan
        self.monitor = monitor  # the 10 Hz monitor timer, cancelled between goals
        self.lock = threading.Lock()
        self.scan = self._subscribe()  # held after the start as after a goal
        self.plans = 0  # plans in flight
        self.idle_since: float | None = monotonic()  # None: a goal is active
        self.used_at = monotonic()  # the robot pose was last wanted then
        self.released = False
        monitor.cancel()

    def _subscribe(self):
        """Subscribe perception/safety_scan: newest only, in a mutually exclusive group."""
        group = MutuallyExclusiveCallbackGroup()
        return self.node.create_subscription(
            SectorScan, 'perception/safety_scan', self.on_scan, SENSOR_LATEST, callback_group=group
        )

    def begin(self, session, goal):
        """Begin a goal: the scan subscribed, the monitor running (the executor woken for it)."""
        with self.lock:
            session.begin(goal)
            self.idle_since, self.released = None, False
            if self.scan is None:
                self.scan = self._subscribe()
        self.monitor.reset()
        wake = getattr(self.node.executor, 'wake', None)  # it may wait without the timer
        if wake is not None:
            wake()

    @contextmanager
    def planning(self):
        """Hold TF while a plan runs (planner/plan too: it needs no goal)."""
        with self.lock:
            self.plans += 1
            self.released = False
        try:
            yield
        finally:
            with self.lock:
                self.plans -= 1
                self.used_at = monotonic()

    def pose_wanted(self):
        """Note that the robot pose was looked up: TF stays IDLE_SEC more."""
        self.used_at, self.released = monotonic(), False

    def tidy(self, active: bool):
        """Drop the scan IDLE_SEC after the last goal, TF when no plan ran for as long either."""
        now = monotonic()
        with self.lock:
            if active:
                self.idle_since = None
                return
            if self.idle_since is None:
                self.idle_since = now
            if self.released or now - self.idle_since <= IDLE_SEC:
                return
            if self.scan is not None:
                self.node.destroy_subscription(self.scan)
                self.scan = None
            if self.plans or now - self.used_at <= IDLE_SEC:
                return
            self.node.release_tf()
            self.released = True
        self.node.log.info('idle: safety scan and TF listener released', idle_sec=IDLE_SEC)
