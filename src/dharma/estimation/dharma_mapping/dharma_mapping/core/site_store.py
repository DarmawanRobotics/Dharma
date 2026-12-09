"""Sites on disk (map, tags, routes, charging point, docked pose, backups), read tolerantly."""

from __future__ import annotations

from dataclasses import dataclass, field
import os
import shutil

from dharma_mapping.core.charging_point import (
    CHARGING_POINT_FILE,
    ChargingPoint,
    read_charging_point,
)
from dharma_mapping.core.dock_pose import DOCK_POSE_FILE, read_dock_pose
from dharma_mapping.core.map_io import BAK, MAP_IMAGE, MAP_YAML, GridMap, load_map
from dharma_mapping.core.pgm import MapError
from dharma_mapping.core.site_pose import SitePose
from dharma_utils.io import (
    PathError,
    SiteLayout,
    SiteTag,
    expand,
    list_sites,
    read_site_tags,
    unique_dir,
    write_tags,
)
from dharma_utils.io import valid_name as _valid_name

TAGS_FILE, ROUTES_DIR = 'tags.json', 'routes'
# archived by a mapping reset: a new map has a new frame
CONTENT = (MAP_YAML, MAP_IMAGE, TAGS_FILE, CHARGING_POINT_FILE, DOCK_POSE_FILE)
ARCHIVE_PREFIX = 'backup'
INT32_MAX, FLOAT32_MAX = 2**31 - 1, 3.4028234663852886e38  # SiteTag.id, SiteTag.size


def valid_name(name: str) -> bool:
    """Return True for a valid site name (1-48 of a-z, 0-9, _ and -)."""
    return isinstance(name, str) and _valid_name(name)


def surveyed(tags: list[SiteTag]) -> int:
    """Return how many tags have a map pose."""
    return sum(t.pose is not None for t in tags)


def out_of_range(tag: SiteTag) -> str:
    """Return why a tag does not fit a SiteTag message (int32 id, float32 size), or ''."""
    if tag.id > INT32_MAX:
        return f'id {tag.id} is above {INT32_MAX}'
    if tag.size > FLOAT32_MAX:
        return f'size {tag.size} m is above {FLOAT32_MAX:.4g}'
    return ''


def declaration_problems(tags: list[SiteTag]) -> list[str]:
    """Return the tags that miss an id, family or size, and the ids or names two tags share."""
    out, seen, names = [], {}, {}
    for tag in tags:
        first_name = names.setdefault(tag.label, tag.frame)
        if first_name != tag.frame:
            out.append(f'tags {first_name!r} and {tag.frame!r} share the name {tag.label!r}')
        reason = out_of_range(tag)
        if reason:
            out.append(f'tag {tag.frame!r} left out of site/tags: {reason}')
            continue
        declared = (('id', tag.id >= 0), ('family', tag.family), ('size', tag.size > 0.0))
        missing = [key for key, present in declared if not present]
        if missing:
            out.append(f'tag {tag.frame!r} declares no {", ".join(missing)}')
        if tag.id < 0:
            continue
        first = seen.setdefault((tag.family, tag.id), tag.frame)
        if first != tag.frame:
            out.append(f'tags {first!r} and {tag.frame!r} share {tag.family} id {tag.id}')
    return out


@dataclass
class SiteSummary:
    """What a site holds, as loaded (problems: what could not be read)."""

    site: str
    map: GridMap | None = None
    tags: int = 0  # surveyed fiducials
    declared: list[SiteTag] = field(default_factory=list)  # every tag of the file, by frame
    routes: list[str] = field(default_factory=list)
    problems: list[str] = field(default_factory=list)
    tag_problems: list[str] = field(default_factory=list)  # the part of problems from tags.json
    charging_point: ChargingPoint | None = None  # charging_point.json (mark_dock)
    point_problems: list[str] = field(default_factory=list)  # the part from charging_point.json
    dock_pose: SitePose | None = None  # dock_pose.json: the robot's map pose on its pile
    dock_problems: list[str] = field(default_factory=list)  # the part from dock_pose.json

    @property
    def has_content(self) -> bool:
        """True when the site has a map or fiducials (a frame worth keeping)."""
        return self.map is not None or self.tags > 0


class SiteStore:
    """The sites under one directory."""

    def __init__(self, sites_dir: str):
        self.root = os.path.abspath(expand(sites_dir))

    def layout(self, site: str) -> SiteLayout:
        """Return the paths of a site; raise PathError for an invalid name."""
        if not valid_name(site):
            raise PathError(
                f'site {site!r} must be 1-48 of a-z, 0-9, _ and -, starting with a letter or digit'
            )
        return SiteLayout(self.root, site)

    def list_sites(self) -> list[str]:
        """Return every site name, sorted."""
        try:
            return list_sites(self.root)
        except OSError:
            return []

    def exists(self, site: str) -> bool:
        """Return True when the site directory exists."""
        return valid_name(site) and os.path.isdir(self.layout(site).root)

    def create(self, site: str) -> str:
        """Create the site directory and routes/ when missing (OSError); return it."""
        layout = self.layout(site)
        os.makedirs(layout.routes, exist_ok=True)
        return layout.root

    def has_map(self, site: str) -> bool:
        """Return True when the site has a map file (readable or not)."""
        return self.exists(site) and os.path.isfile(self.layout(site).map_yaml)

    def declared_tags(self, site: str) -> tuple[list[SiteTag], list[str]]:
        """Return (every tag of the tags file sorted by frame, problems of the file)."""
        if not self.exists(site):
            return [], []
        tags, problems = read_site_tags(self.layout(site).tags)
        return [tags[frame] for frame in sorted(tags)], problems

    def tag_problems(self, site: str) -> tuple[list[SiteTag], list[str]]:
        """Return (the declared tags, problems of the file and of the declarations)."""
        declared, problems = self.declared_tags(site)
        return declared, problems + declaration_problems(declared)

    def tags(self, site: str) -> tuple[int, list[str]]:
        """Return (number of surveyed fiducials, problems of the file)."""
        tags, problems = self.declared_tags(site)
        return surveyed(tags), problems

    def routes(self, site: str) -> list[str]:
        """Return the route files of a site (names in routes/), sorted."""
        if not self.exists(site):
            return []
        try:
            names = os.listdir(self.layout(site).routes)
        except OSError:
            return []
        return sorted(n for n in names if n.endswith('.csv') and not n.startswith('.'))

    def point_path(self, site: str) -> str:
        """Return the charging point file of a site (PathError for an invalid name)."""
        return os.path.join(self.layout(site).root, CHARGING_POINT_FILE)

    def charging_point(self, site: str) -> tuple[ChargingPoint | None, list[str]]:
        """Return (the site's charging point or None, problems of its file)."""
        if not self.exists(site):
            return None, []
        point, problem = read_charging_point(self.point_path(site))
        return point, [problem] if problem else []

    def dock_path(self, site: str) -> str:
        """Return the docked pose file of a site (PathError for an invalid name)."""
        return os.path.join(self.layout(site).root, DOCK_POSE_FILE)

    def dock_pose(self, site: str) -> tuple[SitePose | None, list[str]]:
        """Return (the site's docked pose or None, problems of its file)."""
        if not self.exists(site):
            return None, []
        pose, problem = read_dock_pose(self.dock_path(site))
        return pose, [problem] if problem else []

    def load_map(self, site: str) -> tuple[GridMap | None, list[str]]:
        """Return (the site map or None, problems); a broken map falls back to map.yaml.bak."""
        if not self.exists(site):
            return None, []
        layout = self.layout(site)
        problems = []
        for path in (layout.map_yaml, layout.map_yaml + BAK):
            if not os.path.isfile(path):
                continue
            try:
                grid = load_map(path)
            except MapError as error:
                problems.append(f'map not loaded: {error}')
                continue
            if path.endswith(BAK):
                problems.append(f'using the previous map {os.path.basename(path)}')
            return grid, problems
        return None, problems

    def summary(self, site: str) -> SiteSummary:
        """Load everything a site holds, tolerating broken files."""
        grid, problems = self.load_map(site)
        declared, tag_problems = self.tag_problems(site)
        routes = self.routes(site)
        tags = surveyed(declared)
        point, point_problems = self.charging_point(site)
        dock, dock_problems = self.dock_pose(site)
        problems += tag_problems + point_problems + dock_problems
        return SiteSummary(
            site, grid, tags, declared, routes, problems, tag_problems, point, point_problems,
            dock, dock_problems,
        )  # fmt: skip

    def has_content(self, site: str) -> bool:
        """Return True when the site holds a map, fiducials, routes, a point or a docked pose."""
        if not self.exists(site):
            return False
        layout = self.layout(site)
        files = (
            layout.map_yaml,
            layout.map_yaml + BAK,
            self.point_path(site),
            self.dock_path(site),
        )
        if any(os.path.isfile(f) for f in files):
            return True
        tags, problems = self.tags(site)
        return tags > 0 or bool(problems) or bool(self.routes(site))

    def archive(self, site: str) -> str | None:
        """Move the map, tag poses, charging point, docked pose and routes to backup-<time>/."""
        layout = self.layout(site)
        declared, problems = self.declared_tags(site)
        kept = {
            t.frame: SiteTag(t.frame, t.id, t.family, t.size, t.role, name=t.name)
            for t in declared
            if t.declaration()
        }
        names = [n for name in CONTENT for n in (name, name + BAK)]
        if not problems and not surveyed(declared):
            names.remove(TAGS_FILE)  # declarations only: nothing to archive, it stays
        present = [n for n in names if os.path.exists(os.path.join(layout.root, n))]
        if os.path.isdir(layout.routes) and os.listdir(layout.routes):
            present.append(ROUTES_DIR)
        if not present:
            return None
        backup = unique_dir(layout.root, ARCHIVE_PREFIX)
        for name in present:
            shutil.move(os.path.join(layout.root, name), os.path.join(backup, name))
        os.makedirs(layout.routes, exist_ok=True)
        if TAGS_FILE in present and kept:
            write_tags(layout.tags, kept)  # the declarations stay with the site
        return backup
