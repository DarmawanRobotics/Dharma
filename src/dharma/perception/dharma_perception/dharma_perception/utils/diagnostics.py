"""Per-LiDAR status and the scans' status of lidar_sector_node on diagnostics."""

from __future__ import annotations

from typing import Sequence

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus

from dharma_perception.core.pipeline import ScanResult
from dharma_perception.core.sectors import BLOCKED
from dharma_perception.core.slots import Slot
from dharma_utils.ros.diagnostics import status

PERIOD_SEC = 1.0
PREFIX = 'perception: lidar'
SCANS = 'perception: lidar scans'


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


def scan_status(result: ScanResult | None, safety: bool) -> DiagnosticStatus:
    """Return the scans' status: ERROR while every sector is BLOCKED (or no scan yet), else OK."""
    if result is None:
        return status(SCANS, 'error', 'no scan published yet')
    scans = [result.front, result.safety] if safety else [result.front]
    blocked = sum(int((s <= BLOCKED).sum()) for s in scans)
    total = sum(len(s) for s in scans)
    counts = {'blocked_sectors': blocked, 'sectors': total}
    if blocked < total:
        return status(SCANS, 'ok', f'{blocked} of {total} sectors BLOCKED', **counts)
    why = result.blocked_reason or 'no usable LiDAR sees any sector'
    return status(SCANS, 'error', f'every sector BLOCKED: {why}', **counts)
