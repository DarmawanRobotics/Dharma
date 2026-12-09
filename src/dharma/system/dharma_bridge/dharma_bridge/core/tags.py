"""Tags of the active site for the app: the state's tags, the tag commands' args and answers."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math

from dharma_bridge.core.sites import clean
from dharma_utils.io import SiteTag
from dharma_utils.io.sites import tag_name_problem
from dharma_utils.io.tag_catalog import family_problem, id_problem, role_problem, size_problem

TAG_COMMANDS = ('record_tag', 'edit_tag', 'delete_tag')
MAX_STATE_TAGS = 50  # the state lists this many tags at most (by name)
# A tag localization corrected from this recently counts as in view: the camera gives about 3
# images a second, localization/status comes once a second (and on a change)
TAG_SEEN_SEC = 1.5
TAGS_EVERY_SEC = 1.0  # the state carries the tags this often, and on a change
TAGS_REPEAT = 3  # states in a row that carry a change (a lost datagram does not hide it)
NO_SITE = 'no active site: load a site first'
NOT_LOCALIZED = 'not localized: localize first, a tag is saved as a map pose'
UNCERTAIN = 'localization is uncertain: localize again, a tag is saved as a map pose'
FULL = f'the site has {MAX_STATE_TAGS} tags, the most the app lists: delete one first'
FLAG = '{} must be true or false'
FROM_IT = 'the robot is localized from this tag'
RELOCALIZE = 'localize again (the dock, another tag or a pose estimate)'


@dataclass(frozen=True)
class TagView:
    """One tag of site/tags: its declaration and, once surveyed, its map pose."""

    name: str
    frame: str
    id: int
    family: str
    size: float  # m
    role: str = ''
    surveyed: bool = False
    x: float = 0.0  # m, map frame
    y: float = 0.0
    z: float = 0.0
    yaw: float = 0.0  # rad, the way the printed tag faces

    def stored(self) -> SiteTag:
        """Return the tag as the tags file holds it (the pose left out), for the refusals."""
        name = '' if self.name == self.frame else self.name  # unnamed: it goes by its frame
        return SiteTag(self.frame, self.id, self.family, self.size, self.role, name=name)


def tag_view(msg) -> TagView:
    """Return a SiteTag message as a TagView (no name: a site manager without names, the frame)."""
    pose = (float(v) for v in (msg.x, msg.y, msg.z, msg.yaw))
    return TagView(str(msg.name) or str(msg.frame), str(msg.frame), int(msg.id), str(msg.family),
                   float(msg.size), str(msg.role), bool(msg.surveyed), *pose)  # fmt: skip


def tag_entry(tag: TagView, with_z: bool = False) -> dict:
    """Return a tag in the app's words; x, y (z) and yaw only when it is surveyed."""
    out = {'name': tag.name, 'frame': tag.frame, 'id': tag.id, 'family': tag.family}
    out.update(size=round(tag.size, 4), role=tag.role, surveyed=tag.surveyed)
    if tag.surveyed and all(math.isfinite(v) for v in (tag.x, tag.y, tag.z, tag.yaw)):
        out.update(x=round(tag.x, 3), y=round(tag.y, 3))
        if with_z:
            out['z'] = round(tag.z, 3)
        out['yaw'] = round(tag.yaw, 3)
    return out


def tag_seen(view, age: float, tags) -> str:
    """Return the name of the tag localization corrects from right now, or ''.

    view is localization/status (a LocalizationView or None), age the seconds since it arrived;
    tags the active site's TagViews. The name only: never the frame or the id.
    """
    if view is None or view.state == 'none' or not view.source.startswith('tag:'):
        return ''
    if not view.since_correction + max(0.0, age) <= TAG_SEEN_SEC:  # inf or NaN: not seen
        return ''
    frame = view.source[len('tag:') :]
    return next((t.name for t in tags or () if t.frame == frame), '')


def tag_fields(tags) -> dict:
    """Return the state field tags, by name, at most MAX_STATE_TAGS; none before site/tags."""
    if tags is None:
        return {}
    ordered = sorted(tags, key=lambda t: (t.name.casefold(), t.name))[:MAX_STATE_TAGS]
    return {'tags': [tag_entry(t) for t in ordered]}


def stored_tags(tags) -> dict:
    """Return {frame: SiteTag} of the tags, as the catalogue of dharma_utils takes them."""
    return {t.frame: t.stored() for t in tags or ()}


def _optional(args: dict, key: str, rule):
    """Return the problem of args[key] when it is given (null: not given), else None."""
    value = args.get(key)
    return None if value is None else rule(value)


def _flag(key: str):
    return lambda value: None if isinstance(value, bool) else FLAG.format(key)


def _to(value) -> str | None:
    problem = tag_name_problem(value)
    return problem and 'to' + problem[len('name') :]


def record_refusal(args: dict) -> str | None:
    """Return why the args of record_tag {name, id, size, role?, family?, replace?} are refused."""
    return (
        tag_name_problem(args.get('name'))
        or id_problem(args.get('id'))
        or size_problem(args.get('size'))
        or _optional(args, 'role', role_problem)
        or _optional(args, 'family', family_problem)
        or _optional(args, 'replace', _flag('replace'))
    )


def edit_refusal(args: dict) -> str | None:
    """Return why the args of edit_tag {name, to?, id?, size?, role?, family?} are refused."""
    return (
        tag_name_problem(args.get('name'))
        or _optional(args, 'to', _to)
        or _optional(args, 'id', id_problem)
        or _optional(args, 'size', size_problem)
        or _optional(args, 'role', role_problem)
        or _optional(args, 'family', family_problem)
    )


def delete_refusal(args: dict) -> str | None:
    """Return why the args of delete_tag {name} are refused."""
    return tag_name_problem(args.get('name'))


def recorded(tag: TagView, response, site: str) -> tuple:
    """Return the positive answer (msg, data) of record_tag from localization's response."""
    x, y, z, yaw = (float(v) for v in (response.x, response.y, response.z, response.yaw))
    data = tag_entry(replace(tag, surveyed=True, x=x, y=y, z=z, yaw=yaw), with_z=True)
    data['site'] = site
    spread = f'{response.std_m * 100:.1f} cm, {math.degrees(response.std_yaw):.1f} deg'
    msg = f'{tag.name} recorded as {tag.frame} from {response.samples} detections ({spread})'
    return msg, data


def not_recorded(tag: TagView, why: str, circular: bool = False) -> str:
    """Return the negative answer of record_tag: the tag is declared, its recording failed."""
    # circular: map->odom comes from this tag, so it is not recorded until localized again
    if circular and tag.surveyed:
        return (
            f'{tag.name} not recorded again, its previous pose stays: {FROM_IT}; record_tag '
            f'with replace true clears its pose, then {RELOCALIZE} and record it'
        )
    if circular:
        return f'{tag.name} declared but not recorded: {FROM_IT}; {RELOCALIZE}, then record it'
    if tag.surveyed:
        return f'{tag.name} not recorded again, its previous pose stays: {why}'
    return f'{tag.name} declared but not recorded: {why}; record_tag again to record it'


def clean_names(message, names) -> str:
    """Return clean(message) with the tag names in it kept whole (a name may hold ' /')."""
    text, marks = message if isinstance(message, str) else '', {}
    for i, name in enumerate(sorted({n for n in names if '/' in n}, key=len, reverse=True)):
        if name in text:
            mark = f'\ue000{i}\ue001'
            text, marks[mark] = text.replace(name, mark), name
    text = clean(text)
    for mark, name in marks.items():
        text = text.replace(mark, name)
    return text
