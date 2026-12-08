"""site/set_charging_point of site_manager_node, and following the site's charging_point.json."""

from __future__ import annotations

import math

from dharma_mapping.core.charging_point import charging_point, write_charging_point


class ChargingPointService:
    """The charging point of the active site; mixed into SiteManagerNode (uses its state)."""

    def _on_set_charging_point(self, request, response):
        """Service: store a map pose as the active site's charging point (mark_dock)."""
        point = charging_point(request.x, request.y, request.yaw)
        refusal = self._point_refusal()
        if not refusal and point is None:
            refusal = 'x, y and yaw must be finite'
        if not refusal:
            try:
                write_charging_point(self.store.point_path(self.site), point)
            except (OSError, ValueError) as error:
                refusal = f'cannot write charging_point.json: {error}'
        if refusal:
            response.success, response.message = False, refusal
            self.log.warning('site/set_charging_point refused', site=self.site, reason=refusal)
            return response
        s = self.summary
        s.charging_point = point
        s.problems = [p for p in s.problems if p not in s.point_problems]
        s.point_problems = []
        self.message = f'charging point of {self.site} set: {point.text()}'
        self.log.event(
            'charging_point', site=self.site, x=round(point.x, 3), y=round(point.y, 3),
            yaw_deg=round(math.degrees(point.yaw), 1),
        )  # fmt: skip
        self.publish_status(force=True)
        response.success, response.message = True, self.message
        return response

    def _point_refusal(self) -> str:
        """Return why no charging point can be stored now, or ''."""
        if not self.site:
            return 'no site loaded: load a site first'
        if not self.loc.localized:
            return 'not localized: the charging point is a map pose'
        return ''

    def _refresh_point(self):
        """Follow charging_point.json: an edit or a deletion shows; new problems are logged."""
        s = self.summary
        s.charging_point, problems = self.store.charging_point(self.site)
        if problems == s.point_problems:
            return
        for problem in problems:
            self.log.warning('site charging point problem', site=self.site, problem=problem)
        others = [p for p in s.problems if p not in s.point_problems]
        s.problems, s.point_problems = others + problems, problems
        self.site_message('charging point changed in', s.problems)
