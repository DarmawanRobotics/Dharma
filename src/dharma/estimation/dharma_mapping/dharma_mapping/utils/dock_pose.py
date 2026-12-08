"""site/set_dock_pose and site/clear_dock_pose of site_manager_node; following dock_pose.json."""

from __future__ import annotations

import math

from dharma_mapping.core.dock_pose import clear_dock_pose, write_dock_pose
from dharma_mapping.core.site_pose import site_pose


class DockPoseService:
    """The docked pose of the active site; mixed into SiteManagerNode (uses its state)."""

    def _on_set_dock_pose(self, request, response):
        """Service: store a map pose as the active site's docked pose (localization records it)."""
        pose = site_pose(request.x, request.y, request.yaw)
        refusal = self._dock_refusal(request.site.strip())
        if not refusal and pose is None:
            refusal = 'x, y and yaw must be finite'
        if not refusal:
            try:
                write_dock_pose(self.store.dock_path(self.site), pose)
            except (OSError, ValueError) as error:
                refusal = f'cannot write dock_pose.json: {error}'
        if refusal:
            response.success, response.message = False, refusal
            self.log.warning('site/set_dock_pose refused', site=self.site, reason=refusal)
            return response
        self._dock_changed(pose, f'docked pose of {self.site} set: {pose.text()}')
        self.log.event(
            'dock_pose', site=self.site, x=round(pose.x, 3), y=round(pose.y, 3),
            yaw_deg=round(math.degrees(pose.yaw), 1),
        )  # fmt: skip
        self.publish_status(force=True)
        response.success, response.message = True, self.message
        return response

    def _dock_refusal(self, site: str) -> str:
        """Return why the docked pose of site cannot be stored now, or ''."""
        if not self.site:
            return 'no site loaded: load a site first'
        if site != self.site:
            return f'the docked pose is for {site or "no site"}, the active site is {self.site}'
        return ''

    def _on_clear_dock_pose(self, _request, response):
        """Service: forget the active site's docked pose (kept as dock_pose.json.bak)."""
        refusal = '' if self.site else 'no site loaded: load a site first'
        if not refusal:
            try:
                cleared = clear_dock_pose(self.store.dock_path(self.site))
            except OSError as error:
                refusal = f'cannot clear dock_pose.json: {error}'
            else:
                refusal = '' if cleared else f'{self.site} has no docked pose'
        if refusal:
            response.success, response.message = False, refusal
            self.log.warning('site/clear_dock_pose refused', site=self.site, reason=refusal)
            return response
        self._dock_changed(
            None, f'docked pose of {self.site} cleared (kept as dock_pose.json.bak)'
        )
        self.log.event('dock_pose_cleared', site=self.site)
        self.publish_status(force=True)
        response.success, response.message = True, self.message
        return response

    def _dock_changed(self, pose, message: str):
        """Take a docked pose written or cleared by a service: its file has no problem now."""
        s = self.summary
        s.dock_pose = pose
        s.problems = [p for p in s.problems if p not in s.dock_problems]
        s.dock_problems = []
        self.message = message

    def _refresh_dock(self):
        """Follow dock_pose.json: an edit or a deletion shows; new problems are logged once."""
        s = self.summary
        s.dock_pose, problems = self.store.dock_pose(self.site)
        if problems == s.dock_problems:
            return
        for problem in problems:
            self.log.warning('site docked pose problem', site=self.site, problem=problem)
        others = [p for p in s.problems if p not in s.dock_problems]
        s.problems, s.dock_problems = others + problems, problems
        self.site_message('docked pose changed in', s.problems)
