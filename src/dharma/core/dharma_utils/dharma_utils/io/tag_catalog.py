"""Tags an operator declares by name (the app): AprilTag tag36h11 only, one name and id each."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
import re

from dharma_utils.io.sites import TAG_ROLE_DOCK, SiteTag, tag_name_problem

TAG36H11 = 'tag36h11'
TAG36H11_IDS = 587  # ids 0..586 of the family
TAG_SIZE_MIN, TAG_SIZE_MAX = 0.01, 2.0  # m, edge of the black square
SAME_SIZE = 1e-6  # m: a size this close is the same size
FLAT = 0.1  # the z axis this short in the floor plane: the tag lies flat (beyond about 84 deg)
FRAME_NAME = re.compile(rf'{TAG36H11}:(\d+)')  # a name that reads as a tag's frame
OTHER_NAME = 'choose another name'
UNDECLARED = 'holds a pose without declaration'  # an older file's entry: no id, family, size


class TagRefusedError(ValueError):
    """Why a change to the tags is refused (one line for the operator)."""


@dataclass(frozen=True)
class TagChange:
    """The tags after a change, the tag it concerns (as it is now, or as removed) and a word."""

    tags: dict
    tag: SiteTag
    message: str


def tag_frame(tag_id: int) -> str:
    """Return the TF frame of a tag36h11 id: the child frame apriltag_ros gives it unnamed."""
    return f'{TAG36H11}:{tag_id}'


def facing_yaw(pose) -> float:
    """Return the heading the printed tag faces (z axis) in the floor plane; flat: its x axis."""
    qx, qy, qz, qw = pose[3:7]
    zx, zy = 2.0 * (qx * qz + qw * qy), 2.0 * (qy * qz - qw * qx)
    if math.hypot(zx, zy) < FLAT:
        return math.atan2(2.0 * (qx * qy + qw * qz), 1.0 - 2.0 * (qy * qy + qz * qz))
    return math.atan2(zy, zx)


def id_problem(tag_id) -> str | None:
    """Return why tag_id is no tag36h11 id (an integer 0..586), or None."""
    if isinstance(tag_id, int) and not isinstance(tag_id, bool) and 0 <= tag_id < TAG36H11_IDS:
        return None
    return f'id must be a {TAG36H11} id: an integer 0..{TAG36H11_IDS - 1}'


def size_problem(size) -> str | None:
    """Return why size is no tag size (0.01..2.0 m, the black square's edge), or None."""
    number = isinstance(size, (int, float)) and not isinstance(size, bool)
    if number and math.isfinite(size) and TAG_SIZE_MIN <= size <= TAG_SIZE_MAX:
        return None
    return f'size must be the black square in m: {TAG_SIZE_MIN}..{TAG_SIZE_MAX}'


def role_problem(role) -> str | None:
    """Return why role is no tag role ('' or 'dock'), or None."""
    return None if role in ('', TAG_ROLE_DOCK) else f"role must be '' or '{TAG_ROLE_DOCK}'"


def family_problem(family) -> str | None:
    """Return why family is not tag36h11 (the only family declared by name), or None."""
    return None if family == TAG36H11 else f'family must be {TAG36H11}: the only family'


def find(tags: dict, name: str) -> SiteTag | None:
    """Return the tag whose label (name, else frame) is name, or None."""
    return next((t for t in tags.values() if t.label == name), None)


def declare(
    tags: dict, name: str, tag_id: int, size: float, role: str | None = None, again=False
) -> TagChange:
    """Add a tag36h11 tag by name; the same name, id and size is kept; again: declared anew."""
    # declared anew, its survey is cleared; a pose without declaration under its frame (an older
    # file's) becomes this tag
    _check(name=name, tag_id=tag_id, size=size, role=role)
    old, frame = find(tags, name), tag_frame(tag_id)
    bare = tags.get(frame)
    if bare is not None and undeclared(bare) and old in (None, bare):
        pose, role = None if again else bare.pose, bare.role if role is None else role
        tag = SiteTag(frame, tag_id, TAG36H11, float(size), role, pose, name=name)
        _check_free(tags, tag, bare)
        kept = ', its pose kept' if pose is not None else ''
        return TagChange(_put(tags, bare, tag), tag, f'{name} declared as {frame}{kept}')
    if old is None:
        tag = SiteTag(frame, tag_id, TAG36H11, float(size), role or '', name=name)
        _check_free(tags, tag, None)
        return TagChange({**tags, tag.frame: tag}, tag, f'{name} declared as {tag.frame}')
    same = old.id == tag_id and old.family == TAG36H11 and abs(old.size - size) < SAME_SIZE
    if not same and not again and undeclared(old):
        raise TagRefusedError(f'{name} {UNDECLARED} under {old.frame}: replace declares it anew')
    if not same and not again:
        raise TagRefusedError(
            f'{name} is already {old.family or "a tag"} id {old.id}, {old.size:g} m: '
            'replace declares it anew'
        )
    keep_role = old.role if role is None else role
    if not again:
        tag = replace(old, role=keep_role)
        _check_free(tags, tag, old)
        return TagChange(_put(tags, old, tag), tag, f'{name} kept as {tag.frame}')
    tag = _moved(old, tag_id, TAG36H11, float(size), keep_role)
    _check_free(tags, tag, old)
    word = ', not surveyed any more' if old.pose is not None else ''
    return TagChange(_put(tags, old, tag), tag, f'{name} declared anew as {tag.frame}{word}')


def edit(
    tags: dict,
    name: str,
    to: str | None = None,
    tag_id: int | None = None,
    size: float | None = None,
    role: str | None = None,
    family: str | None = None,
) -> TagChange:
    """Change a tag by name: a new name keeps its pose; another id, size or family clears it."""
    _check(name=name, to=to, tag_id=tag_id, size=size, role=role, family=family)
    old = find(tags, name)
    if old is None:
        raise TagRefusedError(f'no tag {name}')
    if undeclared(old) and (tag_id, size, family) != (None, None, None):
        raise TagRefusedError(f'{name} {UNDECLARED}: record_tag with its id and size declares it')
    new_id = old.id if tag_id is None else tag_id
    new_size = old.size if size is None else float(size)
    new_family = old.family if family is None else family
    moved = new_id != old.id or new_family != old.family or abs(new_size - old.size) >= SAME_SIZE
    tag = _moved(old, new_id, new_family, new_size, old.role) if moved else old
    tag = replace(tag, role=old.role if role is None else role)
    if to is not None and to != old.label:
        if find(tags, to) is not None:
            raise TagRefusedError(f'{to} is the name of another tag')
        tag = replace(tag, name=to)
    _check_free(tags, tag, old)
    if tag == old:
        return TagChange(tags, tag, f'{name}: nothing to change')
    word = ', not surveyed any more: record it again' if moved and old.pose is not None else ''
    return TagChange(_put(tags, old, tag), tag, f'{tag.label} changed{word}')


def delete(tags: dict, name: str) -> TagChange:
    """Remove a tag by name, its declaration and its map pose."""
    old = find(tags, name)
    if old is None:
        raise TagRefusedError(f'no tag {name}')
    rest = {frame: t for frame, t in tags.items() if frame != old.frame}
    return TagChange(rest, old, f'{name} deleted')


def _check(**values):
    """Raise the first problem of the given values (None: not given)."""
    rules = {
        'name': tag_name_problem,
        'to': _to_problem,
        'tag_id': id_problem,
        'size': size_problem,
        'role': role_problem,
        'family': family_problem,
    }
    for key, value in values.items():
        problem = None if value is None else rules[key](value)
        if problem:
            raise TagRefusedError(problem)


def _to_problem(to) -> str | None:
    """Return why to (a new name) is no tag name, or None."""
    problem = tag_name_problem(to)
    return problem and 'to' + problem[len('name') :]


def undeclared(tag: SiteTag) -> bool:
    """Return True for an entry that declares no marker (an older file's pose; name, role: any)."""
    return tag.id < 0 and not tag.family and tag.size <= 0.0


def _moved(old: SiteTag, tag_id: int, family: str, size: float, role: str) -> SiteTag:
    """Return old declared anew, unsurveyed; a frame named after its id follows the new id."""
    named = old.family == TAG36H11 and old.frame == tag_frame(old.id)
    named = named or (undeclared(old) and FRAME_NAME.fullmatch(old.frame) is not None)
    frame = tag_frame(tag_id) if named and family == TAG36H11 else old.frame
    return SiteTag(frame, tag_id, family, size, role, None, name=old.name)  # unnamed: its frame


def _check_free(tags: dict, tag: SiteTag, old: SiteTag | None):
    """Refuse a tag whose frame, id, dock role or name (as a frame) another tag (not old) holds."""
    named = FRAME_NAME.fullmatch(tag.name)
    if named and tag.name != tag.frame:
        raise TagRefusedError(f'{tag.name} is the frame of {TAG36H11} id {named[1]}: {OTHER_NAME}')
    for other in tags.values():
        if old is not None and other.frame == old.frame:
            continue
        if tag.id >= 0 and other.family == tag.family and other.id == tag.id:
            raise TagRefusedError(f'id {tag.id} is taken by {other.label}')
        if other.frame == tag.frame and undeclared(other):
            raise TagRefusedError(f'{tag.frame} {UNDECLARED}: delete it first')
        if other.frame == tag.frame:
            raise TagRefusedError(f'frame {tag.frame} is taken by {other.label}')
        if tag.name and tag.name == other.frame:
            raise TagRefusedError(f'{tag.name} is the frame of {other.label}: {OTHER_NAME}')
        if tag.role == TAG_ROLE_DOCK and other.role == TAG_ROLE_DOCK:
            raise TagRefusedError(f'{other.label} is the dock tag: one per site')


def _put(tags: dict, old: SiteTag, tag: SiteTag) -> dict:
    """Return tags with old replaced by tag (under its frame, which may be another)."""
    out = {frame: t for frame, t in tags.items() if frame != old.frame}
    out[tag.frame] = tag
    return out
