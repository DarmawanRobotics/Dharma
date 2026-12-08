"""Which docking runs: the site's dock tag (site/tags) or its charging point (site/status)."""

from __future__ import annotations

from collections.abc import Iterable

from dharma_navigation.core.docking.state import CHARGING_POINT, TAG

DOCK_ROLE = 'dock'  # SiteTag.ROLE_DOCK


def dock_frame(site: str | None, tags: Iterable[tuple[str, str]]) -> tuple[str, str]:
    """Return (frame, '') of the site's one dock tag, or ('', why) when there is not one."""
    if site is None:
        return '', 'no site/tags received yet: the dock tag comes from the active site'
    if not site:
        return '', 'no site loaded: the dock tag comes from the active site (site/tags)'
    docks = sorted(frame for frame, role in tags if role == DOCK_ROLE)
    if not docks:
        return '', f'site {site} declares no tag with the role dock'
    if len(docks) > 1:
        return '', f'site {site} declares {len(docks)} dock tags ({", ".join(docks)}): one only'
    return docks[0], ''


def choose_mode(mode: str, site: str | None, tags, point_site) -> tuple[str, str, str]:
    """Return (mode, tag frame, '') of the docking to run, or ('', '', why) when none can."""
    # site, tags: site/tags (site None: not heard); point_site: the site/status view (SiteView,
    # None: not heard), with the active site's charging point
    frame, why = dock_frame(site, tags) if mode != CHARGING_POINT else ('', '')
    if mode == TAG:
        return (TAG, frame, '') if frame else ('', '', why)
    if frame:
        return TAG, frame, ''
    point_why = charging_point_refusal(point_site)
    if not point_why:
        return CHARGING_POINT, '', ''
    if mode == CHARGING_POINT:
        return '', '', point_why
    return '', '', f'{why}; no charging point either (mark_dock sets it)'


def charging_point_refusal(view) -> str:
    """Return why the active site has no charging point to dock at, or ''."""
    if view is None:
        return 'no site/status received yet: the charging point comes from the active site'
    if not view.name:
        return 'no site loaded: load a site first'
    if view.point is None:
        return f'site {view.name} has no charging point: mark_dock sets it'
    return ''
