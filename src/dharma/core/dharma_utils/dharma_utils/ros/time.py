from __future__ import annotations

import math
import time

from builtin_interfaces.msg import Time as TimeMsg
from rclpy.clock import Clock, ClockType

STEADY = ClockType.STEADY_TIME


def steady_clock() -> Clock:
    """Return a monotonic clock for watchdogs and timeouts (immune to time jumps)."""
    return Clock(clock_type=STEADY)


def monotonic() -> float:
    """Return monotonic seconds."""
    return time.monotonic()


def to_sec(stamp) -> float:
    """Return a builtin_interfaces/Time as seconds."""
    return stamp.sec + stamp.nanosec * 1e-9


def to_stamp(seconds: float) -> TimeMsg:
    """Return seconds as builtin_interfaces/Time."""
    seconds = max(0.0, seconds)
    sec = math.floor(seconds)
    return TimeMsg(sec=sec, nanosec=round((seconds - sec) * 1e9) % 1_000_000_000)


def stamp_age(node, stamp) -> float:
    """Return how old a header stamp is on the node's clock (negative: from the future)."""
    return node.get_clock().now().nanoseconds * 1e-9 - to_sec(stamp)
