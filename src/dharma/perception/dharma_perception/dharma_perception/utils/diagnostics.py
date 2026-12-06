"""Per-LiDAR status of lidar_sector_node on diagnostics."""

from __future__ import annotations

from typing import Sequence

from diagnostic_msgs.msg import DiagnosticArray

from dharma_perception.core.slots import Slot
from dharma_utils.ros.diagnostics import status

PERIOD_SEC = 1.0
PREFIX = 'perception: lidar'


def lidar_statuses(slots: Sequence[Slot], stamp) -> DiagnosticArray:
    """Return one status per LiDAR: its state, why, and whether it blocks the scans."""
    msg = DiagnosticArray()
    msg.header.stamp = stamp
    for slot in slots:
        source = slot.source
        message = slot.state if slot.usable else f'{slot.state}: {slot.detail}'
        msg.status.append(
            status(
                f'{PREFIX} {source.name or "input"}',
                slot.level(),
                message,
                source.topic,
                state=slot.state,
                topic=source.topic,
                frame=source.frame,
                type=source.type,
                required=source.required,
            )
        )
    return msg
