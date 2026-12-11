"""Configuration of the visibility model of lidar_sector_node (visibility.*)."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.config import param


@dataclass(frozen=True)
class VisibilityConfig:
    """What the sensor heads observe: the unseen space and the visibility-aware obstacle memory."""

    enabled: bool = param(
        False,
        live=False,
        doc='publish perception/safety_unseen; the grid memory replaces memory.* (needs heads)',
    )
    heads: tuple[str, ...] = param(
        (), live=False, doc='TF frames of the sensor heads behind the input topic, one per head'
    )
    elevation_min_deg: float = param(
        -90.0, min=-90.0, max=90.0, unit='deg', live=False, doc='lowest beam in the head frame'
    )
    elevation_max_deg: float = param(
        90.0, min=-90.0, max=90.0, unit='deg', live=False, doc='highest beam in the head frame'
    )
    azimuth_min_deg: float = param(
        -180.0, min=-180.0, max=180.0, unit='deg', live=False, doc='azimuth span start (head x: 0)'
    )
    azimuth_max_deg: float = param(
        180.0, min=-180.0, max=180.0, unit='deg', live=False, doc='azimuth span end'
    )
    range_min: float = param(
        0.1, min=0.0, max=10.0, unit='m', live=False, doc='closer to the beam origin: not seen'
    )
    optical_offset: tuple[float, ...] = param(
        (0.0, 0.0, 0.0),
        live=False,
        unit='m',
        doc='beam origin in the head frame, x y z (RoboSense Airy: 0 0 0.044)',
    )
    masks: tuple[str, ...] = param(
        (),
        live=False,
        doc="mask per head or none (.npz: absolute, ~, $VAR or '<package>/<path>')",
    )
    heights: tuple[float, ...] = param(
        (0.15, 0.4),
        live=False,
        unit='m',
        doc='known free: a live head sees every one of these heights above the floor',
    )
    resolution: float = param(
        0.05, min=0.01, max=0.5, unit='m', live=False, doc='cell size of the table and the grid'
    )
    grid_size: float = param(
        3.0, min=0.5, max=20.0, unit='m', live=False, doc='edge of the odom grid around the robot'
    )
    seen_free_sec: float = param(
        1.0,
        min=0.0,
        max=10.0,
        unit='s',
        live=False,
        doc='space observed this recently: known free',
    )
    memory_sec: float = param(
        10.0,
        min=0.0,
        max=120.0,
        unit='s',
        live=False,
        doc='an unseen obstacle is kept this long while the robot moves (0: no time limit)',
    )
    memory_distance: float = param(
        5.0,
        min=0.0,
        max=100.0,
        unit='m',
        live=False,
        doc='an unseen obstacle is forgotten after this travel (0: by time only)',
    )
    still_forget_sec: float = param(
        0.0,
        min=0.0,
        max=600.0,
        unit='s',
        live=False,
        doc='an unseen obstacle is forgotten this long after last seen, moving or not (0: never)',
    )
    hold_sec: float = param(
        0.0,
        min=0.0,
        max=10.0,
        unit='s',
        live=False,
        doc='an obstacle stays this long after it was last seen, seen free or not (0: no hold)',
    )
    clear_sec: float = param(
        0.0,
        min=0.0,
        max=10.0,
        unit='s',
        live=False,
        doc='an obstacle clears once its cell is seen free this long without a break (0: at once)',
    )
    min_head_points: int = param(
        100,
        min=0,
        max=1000000,
        live=False,
        doc='fewer points in the part of its view no other head shares: dead, sees nothing',
    )
    band_contact: bool = param(
        True,
        live=False,
        doc='returns in the self-filter band: unseen at their range (possibly in contact)',
    )
    body_band: float = param(
        0.0,
        min=0.0,
        max=0.5,
        unit='m',
        live=False,
        doc='unseen space this close to the body (banded footprint, parts) reads known free '
        '(0: off)',
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        problems = []
        if self.enabled and not self.heads:
            problems.append('heads: name the head frames when enabled')
        if self.masks and len(self.masks) != len(self.heads):
            problems.append(f'masks: {len(self.masks)} files for {len(self.heads)} heads')
        if len(self.optical_offset) != 3:
            problems.append('optical_offset: three values x y z')
        if not self.heights:
            problems.append('heights: at least one height')
        if self.elevation_min_deg >= self.elevation_max_deg:
            problems.append('elevation_min_deg must be below elevation_max_deg')
        if self.azimuth_min_deg >= self.azimuth_max_deg:
            problems.append('azimuth_min_deg must be below azimuth_max_deg')
        return problems
