"""Where a site lives on disk: <site>/map.yaml + map.pgm, tags.json, routes/*.csv."""

from __future__ import annotations

from dataclasses import dataclass
import math
import os

from dharma_utils.io.files import read_json, write_json_atomic
from dharma_utils.io.paths import PathError, expand, valid_name

SITES_DIR = '~/dharma/map'
"""The one default of the sites directory (every package, the launch and the boot service)."""

TAG_KEYS = ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')
TAG_ROLE_DOCK = 'dock'
TAG_NAME_MAX = 48  # characters of a tag's name (the operator's label)
_ROLES = ('', TAG_ROLE_DOCK)
_FAMILIES = (
    'tag16h5',
    'tag25h9',
    'tag36h10',
    'tag36h11',
    *(f'aruco_{n}x{n}_{k}' for n in (4, 5, 6, 7) for k in (50, 100, 250, 1000)),
    'aruco_original',
    'aruco_mip_36h12',
)
"""Neutral family names of the tags file; the detector maps them to its library."""


@dataclass(frozen=True)
class SiteTag:
    """One tag of a site's tags file: its declaration and, once surveyed, its map pose."""

    frame: str
    id: int = -1  # -1: not declared
    family: str = ''  # '': not declared
    size: float = 0.0  # m, edge of the black square; 0: not declared
    role: str = ''
    pose: tuple[float, ...] | None = (
        None  # (x, y, z, qx, qy, qz, qw) in the map; None: not surveyed
    )
    name: str = ''  # the operator's label; '': the file names none (label: the frame)

    def __post_init__(self):
        if self.pose is not None:
            object.__setattr__(self, 'pose', tuple(float(v) for v in self.pose))

    @property
    def label(self) -> str:
        """The tag's name, or its frame when the file names none."""
        return self.name or self.frame

    def declaration(self) -> dict:
        """Return the declared fields as they are written in the tags file."""
        out = {'name': self.name} if self.name else {}
        if self.id >= 0:
            out['id'] = self.id
        if self.family:
            out['family'] = self.family
        if self.size > 0.0:
            out['size'] = round(float(self.size), 6)
        if self.role:
            out['role'] = self.role
        return out

    def problems(self) -> list[str]:
        """Return what is wrong with the declaration or the pose."""
        out = _problems(self.id, self.family, self.size, self.role, self.pose)
        problem = tag_name_problem(self.name) if self.name else None
        return [problem, *out] if problem else out


@dataclass(frozen=True)
class SiteLayout:
    """Paths of one site."""

    sites_dir: str
    site: str

    def __post_init__(self):
        if not valid_name(self.site):
            raise PathError(f'invalid site name {self.site!r}')

    @property
    def root(self) -> str:
        """The site directory."""
        return os.path.join(expand(self.sites_dir), self.site)

    @property
    def map_yaml(self) -> str:
        """The map metadata file."""
        return os.path.join(self.root, 'map.yaml')

    @property
    def map_image(self) -> str:
        """The map image."""
        return os.path.join(self.root, 'map.pgm')

    @property
    def tags(self) -> str:
        """The fiducial file."""
        return os.path.join(self.root, 'tags.json')

    @property
    def routes(self) -> str:
        """The routes directory."""
        return os.path.join(self.root, 'routes')


def list_sites(sites_dir: str) -> list[str]:
    """Return the valid site names under sites_dir."""
    root = expand(sites_dir)
    if not os.path.isdir(root):
        return []
    return sorted(n for n in os.listdir(root) if valid_name(n) and os.path.isdir(f'{root}/{n}'))


def tag_name_problem(name) -> str | None:
    """Return why name is no tag name (1-48 characters, no line break or control), or None."""
    ok = isinstance(name, str) and name == name.strip() and name.isprintable()
    if ok and 1 <= len(name) <= TAG_NAME_MAX:
        return None
    return f'name must be 1-{TAG_NAME_MAX} characters, no line break, no space at the ends'


def _problems(tag_id, family, size, role, pose) -> list[str]:
    """Return what is wrong with the fields of a tag (undeclared values pass)."""
    out = []
    if isinstance(tag_id, bool) or not isinstance(tag_id, int) or tag_id < -1:
        out.append(f'id must be an integer >= 0, got {tag_id!r}')
    if family not in ('', *_FAMILIES):
        out.append(f'family {family!r} is unknown (known: tag36h11, aruco_4x4_50, ...)')
    if isinstance(size, bool) or not isinstance(size, (int, float)) or not size >= 0.0:
        out.append(f'size must be a positive number in m, got {size!r}')
    elif not math.isfinite(size):
        out.append(f'size must be finite, got {size!r}')
    if role not in _ROLES:
        out.append(f'role {role!r} is unknown (empty or {TAG_ROLE_DOCK!r})')
    if pose is not None and (len(pose) != len(TAG_KEYS) or not all(map(math.isfinite, pose))):
        out.append(f'pose needs {len(TAG_KEYS)} finite values ({", ".join(TAG_KEYS)})')
    return out


def _load(path: str) -> tuple[dict, list[str]]:
    """Return the raw object of a tags file and the problem that made it unreadable."""
    data, error = read_json(path)
    if error:
        return {}, [error]
    if data is None:
        return {}, []
    if not isinstance(data, dict):
        return {}, [f'{path}: expected an object of tag frames']
    return data, []


def _pose(value: dict) -> tuple[tuple | None, str | None]:
    """Return the pose of an entry (None: not surveyed) and a problem."""
    if not any(k in value for k in TAG_KEYS):
        return None, None
    try:
        pose = tuple(float(value[k]) for k in TAG_KEYS)
    except (KeyError, TypeError, ValueError):
        return None, f'pose needs {", ".join(TAG_KEYS)}'
    if not all(math.isfinite(v) for v in pose):
        return None, 'pose is not finite'
    return pose, None


def _field_problem(key: str, value) -> str | None:
    """Return what is wrong with a declared field as written in the file."""
    if key == 'name':
        return tag_name_problem(value)
    if key == 'size' and value == 0:
        return 'size must be a positive number in m, got 0'
    fields = {'id': -1, 'family': '', 'size': 0.0, 'role': ''}
    fields[key] = value
    problems = _problems(fields['id'], fields['family'], fields['size'], fields['role'], None)
    return problems[0] if problems else None


def read_site_tags(path: str) -> tuple[dict[str, SiteTag], list[str]]:
    """Return ({frame: SiteTag}, problems) for every entry, surveyed or not."""
    data, problems = _load(path)
    return _entries(path, data, problems), problems


def _entries(path: str, data: dict, problems: list[str]) -> dict[str, SiteTag]:
    """Return {frame: SiteTag} of a tags file's raw object; add what is wrong to problems."""
    tags = {}
    for frame, value in data.items():
        if not isinstance(value, dict):
            problems.append(f'{path}: tag {frame!r} skipped (expected an object)')
            continue
        declared = {}
        for key in ('name', 'id', 'family', 'size', 'role'):
            if key not in value:
                continue
            problem = _field_problem(key, value[key])
            if problem:
                problems.append(f'{path}: tag {frame!r}: {problem}')
            else:
                declared[key] = value[key]
        pose, problem = _pose(value)
        if problem:
            problems.append(f'{path}: tag {frame!r}: {problem}')
        tags[str(frame)] = SiteTag(str(frame), **declared, pose=pose)
    return tags


def write_tags(path: str, tags: dict[str, tuple | SiteTag]):
    """Write the surveyed poses atomically (.bak kept); every declaration in the file stays."""
    old, _ = _load(path)  # an unreadable file has nothing to keep; its .bak keeps it
    data = {}
    for frame, value in old.items():
        kept = (
            {k: v for k, v in value.items() if k not in TAG_KEYS}
            if isinstance(value, dict)
            else {}
        )
        if kept:
            data[frame] = kept
    for frame, value in tags.items():
        entry = data.get(frame, {})
        pose = value
        if isinstance(value, SiteTag):
            problems = value.problems()
            if value.frame != frame:
                problems.append(f'frame {value.frame!r} differs from its key')
            if problems:
                raise ValueError(f'tag {frame!r}: {"; ".join(problems)}')
            entry.update(value.declaration())
            pose = value.pose
        if pose is not None:
            if len(pose) != len(TAG_KEYS):
                raise ValueError(
                    f'tag {frame!r}: expected {len(TAG_KEYS)} values, got {len(pose)}'
                )
            entry.update({k: round(float(v), 6) for k, v in zip(TAG_KEYS, pose)})
        data[frame] = entry
    write_json_atomic(path, data)


def write_site_tags(path: str, tags: dict[str, SiteTag]):
    """Write exactly these tags (declaration and pose) atomically (.bak kept); others go."""
    old, _ = _load(path)
    data = {}
    for frame, tag in tags.items():
        problems = tag.problems() + ([] if tag.frame == frame else ['frame differs from its key'])
        if problems:
            raise ValueError(f'tag {frame!r}: {"; ".join(problems)}')
        value = old.get(frame)
        known = ('name', 'id', 'family', 'size', 'role', *TAG_KEYS)
        entry = (
            {k: v for k, v in value.items() if k not in known} if isinstance(value, dict) else {}
        )
        entry.update(tag.declaration())
        if tag.pose is not None:
            entry.update({k: round(float(v), 6) for k, v in zip(TAG_KEYS, tag.pose)})
        data[frame] = entry
    write_json_atomic(path, data)


def write_tag_poses(path: str, poses: dict[str, tuple], held: dict[str, SiteTag]) -> list[str]:
    """Write poses of the tags the file still holds as held (id, family, size); return the rest."""
    # one read and one atomic write (.bak kept); ValueError when the file has problems
    data, problems = _load(path)
    tags = _entries(path, data, problems)
    if problems:
        raise ValueError('; '.join(problems))
    same = {f for f in poses if f in tags and f in held and _shape(tags[f]) == _shape(held[f])}
    left = [f for f in poses if f not in same]
    for frame in (f for f in poses if f not in left):
        entry = {k: v for k, v in data[frame].items() if k not in TAG_KEYS}
        data[frame] = {**entry, **{k: round(float(v), 6) for k, v in zip(TAG_KEYS, poses[frame])}}
    if len(left) < len(poses):
        write_json_atomic(path, data)
    return left


def _shape(tag: SiteTag) -> tuple:
    """Return what a tag's pose was measured with: its id, family and size."""
    return tag.id, tag.family, round(float(tag.size), 6)
