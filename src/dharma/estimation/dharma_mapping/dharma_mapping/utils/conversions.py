"""Message <-> core conversions: grids, LocalizationStatus, MappingStatus, SiteStatus, SiteTags."""

from __future__ import annotations

import array

from nav_msgs.msg import OccupancyGrid
import numpy as np

from dharma_interfaces.msg import LocalizationStatus, MappingStatus, SiteStatus, SiteTag, SiteTags
from dharma_mapping.core.grid import LogOddsGrid
from dharma_mapping.core.map_io import GridMap
from dharma_mapping.core.session import Localization, LocState
from dharma_mapping.core.site_store import SiteSummary, out_of_range
from dharma_utils.io import SiteTag as StoredTag
from dharma_utils.io.tag_catalog import facing_yaw
from dharma_utils.ros.convert import msg_yaw, yaw_quat_msg


def grid_msg(grid: GridMap | None, frame: str, stamp) -> OccupancyGrid:
    """Return a GridMap as an OccupancyGrid (empty when grid is None: no map yet)."""
    msg = OccupancyGrid()
    msg.header.stamp = stamp
    msg.header.frame_id = frame
    msg.info.map_load_time = stamp
    if grid is None:
        return msg
    msg.info.resolution = float(grid.resolution)
    msg.info.width, msg.info.height = grid.width, grid.height
    msg.info.origin.position.x = float(grid.origin_x)
    msg.info.origin.position.y = float(grid.origin_y)
    msg.info.origin.orientation = yaw_quat_msg(grid.origin_yaw)
    msg.data = array.array('b', np.ascontiguousarray(grid.data, dtype=np.int8).tobytes())
    return msg


def log_odds_msg(grid: LogOddsGrid, frame: str, stamp) -> OccupancyGrid:
    """Return the live grid as an OccupancyGrid."""
    return grid_msg(grid.to_grid_map(), frame, stamp)


def msg_grid(msg: OccupancyGrid) -> GridMap:
    """Return an OccupancyGrid as a GridMap."""
    yaw = msg_yaw(msg.info.origin.orientation)
    data = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
    origin = msg.info.origin.position
    return GridMap(data, float(msg.info.resolution), origin.x, origin.y, yaw)


def localization(msg: LocalizationStatus) -> Localization:
    """Return the core view of a LocalizationStatus (unknown states count as NONE)."""
    try:
        state = LocState(int(msg.state))
    except ValueError:
        state = LocState.NONE
    return Localization(state, str(msg.source))


def mapping_status(
    stamp, active: bool, site: str, grid: LogOddsGrid, rejected: int, message: str
) -> MappingStatus:
    """Return a MappingStatus."""
    msg = MappingStatus()
    msg.header.stamp = stamp
    msg.active = active
    msg.site = site
    msg.scans = int(grid.scans)
    msg.rejected = int(rejected)
    msg.resolution = float(grid.resolution)
    msg.width, msg.height = grid.width, grid.height
    msg.known_area_m2 = float(grid.known_area())
    msg.message = message
    return msg


def site_tag_msg(t: StoredTag) -> SiteTag:
    """Return one tag of the tags file as a SiteTag: its declaration, its map pose if surveyed."""
    msg = SiteTag(frame=t.frame, name=t.label, id=int(t.id), family=t.family, role=t.role)
    msg.size = float(t.size)
    if t.pose is not None:
        msg.surveyed = True
        msg.x, msg.y, msg.z = (float(v) for v in t.pose[:3])
        msg.yaw = facing_yaw(t.pose)
    return msg


def site_tags_msg(site: str, tags: list[StoredTag], stamp) -> SiteTags:
    """Return the declared tags of a site as a SiteTags (tags that do not fit are left out)."""
    msg = SiteTags(site=site)
    msg.header.stamp = stamp
    msg.tags = [site_tag_msg(t) for t in tags if not out_of_range(t)]
    return msg


def site_status(
    site: str, s: SiteSummary, sites, mapping: bool, message: str, stamp
) -> SiteStatus:
    """Return the site/status of the active site: what it holds, its charging and docked poses."""
    msg = SiteStatus(site=site, sites=list(sites), has_map=s.map is not None, mapping=mapping)
    msg.tags, msg.routes, msg.message = s.tags, len(s.routes), message
    if s.charging_point is not None:
        point = s.charging_point
        msg.has_charging_point = True
        msg.charging_x, msg.charging_y, msg.charging_yaw = point.x, point.y, point.yaw
    if s.dock_pose is not None:
        dock = s.dock_pose
        msg.has_dock_pose = True
        msg.dock_x, msg.dock_y, msg.dock_yaw = dock.x, dock.y, dock.yaw
    msg.header.stamp = stamp
    return msg
