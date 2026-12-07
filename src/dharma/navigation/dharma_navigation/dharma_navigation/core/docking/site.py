"""The dock tag: the tag that the active site declares with the role dock (site/tags)."""

from __future__ import annotations

from collections.abc import Iterable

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
