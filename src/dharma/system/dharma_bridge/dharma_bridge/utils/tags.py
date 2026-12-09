"""Tags of the active site: site/tags in the state, record_tag, edit_tag and delete_tag."""

from __future__ import annotations

from dharma_bridge.core.sites import CHANGING, NO_STATUS, TAGS
from dharma_bridge.core.tags import (
    NO_SITE,
    NOT_LOCALIZED,
    delete_refusal,
    edit_refusal,
    not_recorded,
    record_refusal,
    recorded,
    stored_tags,
    tag_entry,
    tag_view,
)
from dharma_bridge.utils.clients import Chain, Clients, Step
from dharma_bridge.utils.site_jobs import HOLD_TAGS, clean_judge
from dharma_interfaces.msg import SiteTags
from dharma_interfaces.srv import RecordTag, SetTag
from dharma_utils.io import tag_catalog as catalog
from dharma_utils.ros import LATCHED

DECLARE, EDIT, DELETE = 'site/declare_tag', 'site/edit_tag', 'site/delete_tag'
RECORD = 'localization/record_tag'


class TagRecordJob:
    """record_tag: site/declare_tag, then localization/record_tag of the frame it declared."""

    # The two calls share timeout: the whole job answers within it, as the app waits for it.

    def __init__(self, clients, request, timeout: float, now: float):
        self._clients, self._deadline = clients, now + timeout
        self.tag = None  # the TagView site/declare_tag answered, None before
        step = Step(SetTag, DECLARE, request, judge=clean_judge)
        self._chain = Chain(clients, [step], timeout, now)

    def poll(self, now: float) -> tuple | None:
        """Return None while it runs, then the answer (ok, message, data)."""
        result = self._chain.poll(now)
        if result is None:
            return None
        ok, message, response = result
        if self.tag is not None:
            if not ok:
                return False, not_recorded(self.tag, message), None
            return (True, *recorded(self.tag, response))
        if not ok:
            return False, message, None
        self.tag = tag_view(response.tag)
        request = RecordTag.Request(frame=self.tag.frame)
        step = Step(RecordTag, RECORD, request, judge=clean_judge)
        self._chain = Chain(self._clients, [step], max(0.0, self._deadline - now), now)
        return self.poll(now)  # a missing service answers at once


class TagCommands:
    """Follow site/tags for the state; answer the tag commands of the active site."""

    def __init__(self, node, commands, sites, inputs, config):
        self._node, self._commands, self._sites, self._inputs = node, commands, sites, inputs
        self._long = config.commands.long_call_timeout_sec
        self._clients = Clients(node)
        self._tags: tuple | None = None  # TagView of every tag of site/tags; None: not heard
        self._tags_site = ''  # the site site/tags named
        node.create_subscription(SiteTags, 'site/tags', node.guarded(self._on_tags), LATCHED)

    def handlers(self) -> dict:
        """Return the tag commands."""
        return {
            'record_tag': self._record_tag,
            'edit_tag': self._edit_tag,
            'delete_tag': self._delete_tag,
        }

    def view(self) -> tuple | None:
        """Return the tags of the next state message (None before site/tags is heard)."""
        return self._tags

    def _on_tags(self, msg: SiteTags):
        self._tags, self._tags_site = tuple(tag_view(t) for t in msg.tags), msg.site

    # commands -----------------------------------------------------------------------------

    def _record_tag(self, command, now: float):
        args = command.args
        role, again = args.get('role'), args.get('replace') or False
        name, tag_id, size = args.get('name'), args.get('id'), args.get('size')
        refusal = record_refusal(args) or self._refusal(now)
        loc = self._inputs.localization
        if refusal is None and (loc is None or loc.state != 'localized'):
            refusal = NOT_LOCALIZED
        refusal = refusal or self._early(catalog.declare, name, tag_id, size, role, again)
        if refusal is not None:
            self._commands.finish(command.id, False, refusal)
            return
        request = SetTag.Request(name=name, id=tag_id, size=float(size), replace=again)
        request.role, request.set_role = role or '', role is not None
        holds = self._sites.holds
        token = holds.begin(HOLD_TAGS, now, self._long + 1.0)

        def end(_ok: bool = True):
            holds.end(HOLD_TAGS, token)

        def poll(job, at: float) -> bool:
            result = job.poll(at)
            if result is not None:
                end()
                self._commands.finish(command.id, *result)
            return result is not None

        job = TagRecordJob(self._clients, request, self._long, now)
        holds.track(token, job, end)
        self._node.log.info('record_tag', name=name, tag_id=tag_id, size=size, id=command.id)
        self._commands.running(command.id, job, poll)

    def _edit_tag(self, command, now: float):
        args = command.args
        values = {k: args.get(k) for k in ('to', 'id', 'size', 'role', 'family')}
        refusal = edit_refusal(args) or self._refusal(now)
        refusal = refusal or self._early(
            catalog.edit, args.get('name'), values['to'], values['id'], values['size'],
            values['role'], values['family'],
        )  # fmt: skip
        if refusal is not None:
            self._commands.finish(command.id, False, refusal)
            return
        request = SetTag.Request(name=args['name'], new_name=values['to'] or '')
        request.id = -1 if values['id'] is None else values['id']
        request.size = 0.0 if values['size'] is None else float(values['size'])
        request.role, request.set_role = values['role'] or '', values['role'] is not None
        request.family = values['family'] or ''
        self._change(command, EDIT, request, now)

    def _delete_tag(self, command, now: float):
        name = command.args.get('name')
        refusal = delete_refusal(command.args) or self._refusal(now)
        refusal = refusal or self._early(catalog.delete, name)
        if refusal is not None:
            self._commands.finish(command.id, False, refusal)
            return
        self._change(command, DELETE, SetTag.Request(name=name), now)

    # helpers ------------------------------------------------------------------------------

    def _refusal(self, now: float) -> str | None:
        """Return why no tag of the active site may change now, or None."""
        sites = self._sites
        if sites.changing(now):
            return CHANGING
        if sites.holds.held(HOLD_TAGS, now):
            return TAGS
        if not sites.heard:
            return NO_STATUS
        return None if sites.site else NO_SITE

    def _early(self, change, *values) -> str | None:
        """Return the site manager's refusal of change on the active site's tags, or None."""
        if self._tags is None or self._tags_site != self._sites.site:
            return None  # site/tags of another site, or not heard: the site manager judges
        try:
            change(stored_tags(self._tags), *values)
        except catalog.TagRefusedError as error:
            return str(error)
        return None

    def _change(self, command, service: str, request, now: float):
        """Call a tag service; answer with its message and the tag (delete: name and frame)."""
        name = request.name

        def poll(job: Chain, at: float) -> bool:
            result = job.poll(at)
            if result is None:
                return False
            ok, message, response = result
            data = None
            if ok:
                tag = tag_view(response.tag)
                data = {'name': name, 'frame': tag.frame} if service == DELETE else None
                data = data or tag_entry(tag, with_z=True)
            self._commands.finish(command.id, ok, message, data)
            return True

        step = Step(SetTag, service, request, judge=clean_judge)
        self._node.log.info(service, name=name, id=command.id)
        self._commands.running(command.id, Chain(self._clients, [step], self._long, now), poll)
