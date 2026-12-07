"""Sectors of the safety scan without data in AUTO (a partial-coverage scanner, a silent lidar)."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.config import param

TURN_MARGIN_M = 0.10


@dataclass(frozen=True)
class BlindConfig:
    """How far a turn may swing the body into directions without data (read-only)."""

    turn_margin_m: float = param(
        TURN_MARGIN_M,
        min=0.0,
        max=0.5,
        unit='m',
        live=False,
        doc='swept corners may enter sectors without data this far; driving into them never',
    )
