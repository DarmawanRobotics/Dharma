"""site/declare_tag, site/edit_tag, site/delete_tag of site_manager_node: tags by their name."""

from __future__ import annotations

import os

from dharma_interfaces.srv import SetTag
from dharma_mapping.utils.conversions import site_tag_msg
from dharma_utils.io import read_site_tags, write_site_tags
from dharma_utils.io import tag_catalog as catalog

NO_SITE = 'no site loaded: load a site first'


def _given(value, unset):
    """Return value, or None when it is the request's 'keep it' value."""
    return None if value == unset else value


def declare(tags: dict, r) -> catalog.TagChange:
    """site/declare_tag: add the tag, keep it, or (replace) declare it anew."""
    if r.family:
        _refuse(catalog.family_problem(r.family))
    role = r.role if r.set_role else None
    return catalog.declare(tags, r.name, r.id, r.size, role, r.replace)


def edit(tags: dict, r) -> catalog.TagChange:
    """site/edit_tag: change the fields given."""
    return catalog.edit(
        tags,
        r.name,
        to=_given(r.new_name, ''),
        tag_id=_given(r.id, -1),
        size=_given(r.size, 0.0),
        role=r.role if r.set_role else None,
        family=_given(r.family, ''),
    )


def delete(tags: dict, r) -> catalog.TagChange:
    """site/delete_tag: remove the tag."""
    return catalog.delete(tags, r.name)


def _refuse(problem: str | None):
    if problem:
        raise catalog.TagRefusedError(problem)


class TagService:
    """The tags of the active site by name; mixed into SiteManagerNode (uses its state)."""

    def tag_services(self, group):
        """Offer site/declare_tag, site/edit_tag and site/delete_tag in group."""
        for name, change in (('declare_tag', declare), ('edit_tag', edit),
                             ('delete_tag', delete)):  # fmt: skip
            self.create_service(
                SetTag, f'site/{name}', self._tag_service(name, change), callback_group=group
            )

    def _tag_service(self, name: str, change):
        def serve(request, response):
            ok, message, tag = self.change_tags(change, request)
            response.success, response.message = ok, message
            if tag is not None:
                response.tag = site_tag_msg(tag)
            (self.log.info if ok else self.log.warning)(
                f'site/{name}', site=self.site, tag=request.name, result=message
            )
            return response

        return serve

    def change_tags(self, change, request) -> tuple:
        """Apply change to the active site's tags file; return (ok, message, the tag or None)."""
        if not self.site:
            return False, NO_SITE, None
        path = self.store.layout(self.site).tags
        tags, problems = read_site_tags(path) if os.path.exists(path) else ({}, [])
        if problems:
            return False, f'tags.json has problems, fix it first: {problems[0]}', None
        try:
            result = change(tags, request)
        except catalog.TagRefusedError as error:
            return False, str(error), None
        message = result.message
        if result.tags != tags:
            try:
                write_site_tags(path, result.tags)
            except (OSError, ValueError) as error:
                return False, f'cannot write tags.json: {error}', None
            self._refresh_tags()
            self.publish_tags()
            self.publish_status()
            ok, why = self.hand_tags(create=False)
            if not ok:
                message += f' (localization reads it later: {why})'
        return True, message, result.tag
