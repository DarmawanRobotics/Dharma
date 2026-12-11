"""Check a robot config folder against the built stack, as the launch reads it (no launch)."""

# check_folder(path) -> problems: the files the robot launch would stop on or that drifted from
# the stack. A robot that is not measured yet (or names no LiDAR or odometry yet) passes, and
# pending(path) lists what is still to be written in; strict=True counts those as problems.
# Needs the built stack (the package defaults come from its dharma.console entry points); the
# simulator checks need dharma_sim and are left out without it.

from __future__ import annotations

from dataclasses import replace
import os

from dharma_bringup import bringup, stack, testing, wiring
from dharma_bringup.bringup import BringupError
from dharma_bringup.pairing import visibility_problems
from dharma_bringup.product import product_defaults
from dharma_utils.config import dotted
from dharma_utils.robot import MEASURED

ROBOT, BRINGUP, STACK, SIM = 'robot.yaml', 'bringup.yaml', 'stack.yaml', 'sim.yaml'
RETIRED_TAG_KEYS = ('tag.frame', 'tag.frames', 'ids')  # a site's tags.json names the tags
# A swept lane no wider than the LiDAR self-filter band does not see a wall inside the band ahead
# (a sim of the narrow-aisle profile drove into one): every lane reaches this far beyond it.
SELF_FILTER_GAP = 0.01
SELF_MARGIN = ('lidar_sector_node', 'filter.self_margin')
SELF_MARGIN_SIDE = ('lidar_sector_node', 'filter.self_margin_side')  # negative: self_margin
LANES = (
    ('control_mux_node', 'field.lateral_margin'),
    ('path_follower_node', 'safety.lateral_margin'),
)
SHIFT, GUARD = ('path_follower_node', 'path_shift.clearance'), LANES[1]
FIELD_MARGIN, PASS_MARGIN = (
    ('control_mux_node', 'field.margin'),
    ('path_follower_node', 'safety.pass_margin'),
)
STATIC = ('control_mux_node', 'field.static_enabled')  # on: static obstacles passed by these
STATIC_LANE = ('control_mux_node', 'field.static_lateral_margin')  # (negative: the moving size)
STATIC_MARGIN = ('control_mux_node', 'field.static_margin')


def console_entries() -> list[dict]:
    """Return the nodes() dictionary of every dharma.console entry point of the built stack."""
    from dharma_utils.plugins import entry_points

    return [point.load()() for point in entry_points('dharma.console')]


def sim_stack_file() -> str:
    """Return dharma_sim's config/stack.yaml; '' when dharma_sim is not installed."""
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

    try:
        share = get_package_share_directory(stack.SIM[0])
    except (LookupError, PackageNotFoundError):  # a robot-only workspace
        return ''
    return os.path.join(share, 'config', 'stack.yaml')


def folder_file(folder: str, name: str) -> str:
    """Return a file of the folder; '' when it has none."""
    path = os.path.join(folder, name)
    return path if os.path.isfile(path) else ''


def sim_files(folder: str) -> list[str]:
    """Return the stack files of sim.launch.py in order ('': absent); [] without dharma_sim."""
    shipped = sim_stack_file()
    return [folder_file(folder, STACK), shipped, folder_file(folder, SIM)] if shipped else []


def package_defaults(below=(), entries=None) -> dict:
    """Return node -> {parameter: Entry}: the package defaults, then the files below (in order)."""
    from ament_index_python.packages import get_package_share_directory

    defaults = {}
    under = [bringup.load_params(path) for path in below if path]
    for info in console_entries() if entries is None else entries:
        root = get_package_share_directory(info['package'])
        files = [bringup.load_params(os.path.join(root, name)) for name in info['defaults']]
        defaults.update(testing.package_defaults(info, files + under))
    return defaults


def restated(path: str, below=(), allowed=(), entries=None) -> list[str]:
    """Return what path restates of the defaults under the files below, and stale allowed ones."""
    # allowed: 'node:parameter' restated on purpose; one that no longer restates is stale
    defaults = package_defaults(below, entries)
    if not defaults:
        return []
    overrides = bringup.load_params(path)
    found = [f'{e} restates the default' for e in testing.restated(overrides, defaults, allowed)]
    stale = sorted(set(allowed) - set(testing.restated(overrides, defaults)))
    return found + [f'{e} is allowed to restate the default but no longer does' for e in stale]


def margin_problems(files: list[str], entries=None, robot: str = '') -> list[str]:
    """Return the lane margins of the files (merged, on the defaults) that do not hold."""
    # files: the stack file and, at launch, the tuning file the app wrote (it may shrink them);
    # robot: the robot file, for the gap a turn keeps ahead (robot.limits.turn_front_clearance)
    defaults = package_defaults([f for f in files if f], entries)

    def value(node: str, name: str):
        entry = defaults.get(node, {}).get(name)
        return None if entry is None else entry.default

    # the lanes are beside the body: the band there is the side one (negative: self_margin)
    band, source, problems = value(*SELF_MARGIN), SELF_MARGIN, []
    side = value(*SELF_MARGIN_SIDE)
    if side is not None and side >= 0.0:
        band, source = side, SELF_MARGIN_SIDE
    static = value(*STATIC) is True  # the static sizes too (negative: the moving ones, skipped)
    lanes = [(*n, value(*n)) for n in LANES + (STATIC_LANE,) * static]
    gaps = [(*n, value(*n)) for n in (FIELD_MARGIN,) + (STATIC_MARGIN,) * static]
    for node, name, lane in lanes:
        if band is not None and lane is not None and 0.0 <= lane < band + SELF_FILTER_GAP - 1e-9:
            problems.append(
                f'{node} {name} {lane:g} m must be {SELF_FILTER_GAP:g} m beyond'
                f' {source[0]} {source[1]} {band:g} m: a wall in the band is not seen'
            )
    if robot:
        front = turn_front_clearance(robot)
        gaps += [('robot', 'limits.turn_front_clearance', front)] if front else []
    for node, name, gap in gaps:
        if band is not None and gap is not None and 0.0 <= gap < band + SELF_FILTER_GAP - 1e-9:
            problems.append(
                f'{node} {name} {gap:g} m must be {SELF_FILTER_GAP:g} m beyond {SELF_MARGIN[1]}'
                f' {band:g} m: an obstacle in the band ahead is not seen'
            )
    field, passing = value(*FIELD_MARGIN), value(*PASS_MARGIN)
    if field is not None and passing is not None and passing < field - 1e-9:
        problems.append(
            f'{PASS_MARGIN[0]} {PASS_MARGIN[1]} {passing:g} m is below {FIELD_MARGIN[1]}'
            f' {field:g} m: the mux stops passes the guard plans'
        )
    shift, guard = value(*SHIFT), value(*GUARD)
    if shift is not None and guard is not None and shift < guard - 1e-9:
        problems.append(
            f'{SHIFT[0]} {SHIFT[1]} {shift:g} m is below {GUARD[1]} {guard:g} m: the path shift'
            ' plans passes the guard refuses'
        )
    return problems


def turn_front_clearance(robot: str) -> float:
    """Return robot.limits.turn_front_clearance of a robot file (0: not set)."""
    section = bringup.load_params(robot).get(bringup.WILDCARD, {}).get('ros__parameters', {})
    value = dotted(section).get('robot.limits.turn_front_clearance', 0.0)
    return float(value) if isinstance(value, (int, float)) else 0.0


def retired_tag_keys(path: str) -> list[str]:
    """Return 'node: parameter' for every tag.frame, tag.frames or ids the file sets."""
    found = []
    for node, section in bringup.load_params(path).items():
        for name in dotted(section.get('ros__parameters', {})):
            if any(f'.{name}'.endswith(f'.{key}') for key in RETIRED_TAG_KEYS):
                found.append(f'{node}: {name}')
    return found


def old_docking_names(path: str) -> list[str]:
    """Return the renamed docking_node parameters the file still sets."""
    from dharma_navigation.core.config.docking import RENAMED

    section = bringup.load_params(path).get(stack.DOCKING_NODE, {})
    return sorted(set(dotted(section.get('ros__parameters', {}))) & set(RENAMED))


def sim_docking(bringup_file: str) -> bool:
    """Return whether sim.launch.py starts docking_node with bringup_file ('': none)."""
    from dharma_bringup import launch

    sim_own = {name: type(default) for name, (default, _) in launch.SIM_OWN.items()}
    shared, block = (
        product_defaults(bringup_file, launch.SIM_ARGUMENTS, sim_own) if bringup_file else ({}, {})
    )
    return bringup.truthy({**shared, **block}.get('docking', stack.Options().docking))


def sim_docking_problems(bringup_file: str, files: list[str]) -> list[str]:
    """Return a problem when the simulator docks without a charging confirmation."""
    if not files or not sim_docking(bringup_file):
        return []  # no simulator here, or the robot leaves docking off on it
    section = bringup.merge_files(files).get(stack.DOCKING_NODE, {}).get('ros__parameters', {})
    if dotted(section).get('charge.confirm_timeout_sec', 0) > 0:
        return []
    return [f'{SIM}: docking_node on the simulator needs charge.confirm_timeout_sec > 0']


def unnamed_lidar(given: dict) -> list[str]:
    """Return the empty LiDAR topic and frame fields of a robot file's dotted '/**' values."""
    return [
        key
        for key, value in given.items()
        if key.startswith('robot.sensors.lidar.') and key.endswith(('.topic', '.frame'))
        if not value
    ]


def robot_file_check(path: str) -> tuple[list[str], list[str]]:
    """Return (problems, pending) of a robot file as the robot launch reads it."""
    # pending: the fields still to be written in (unmeasured, an unnamed LiDAR, the odometry of an
    # external estimator). The launch must name each one when it stops on it: an error that does
    # not is a problem, and so is any other error.
    try:
        data = bringup.load_params(path).get(bringup.WILDCARD, {})
    except BringupError as error:
        return [str(error)], []
    given = dotted(data.get('ros__parameters', {}))
    lidar = unnamed_lidar(given)
    unset = [f'robot.{name}' for name in MEASURED if given.get(f'robot.{name}') is None]
    first = lidar or unset  # the launch stops on the LiDAR first, naming every empty field
    try:
        profile = bringup.robot_profile(path)
    except BringupError as error:
        unnamed = [name for name in first if name not in str(error)] if first else None
        if unnamed == []:
            return [], lidar + unset
        missing = f' (the error does not name {", ".join(unnamed)})' if unnamed else ''
        return [f'{ROBOT}: {error}{missing}'], lidar + unset
    return odometry_check(profile)


def odometry_check(profile) -> tuple[list[str], list[str]]:
    """Return (problems, pending) of the odometry the robot launch watches."""
    method = bringup.odometry_methods().get(profile.odometry.method or 'external')
    if method is None:
        return [f'{ROBOT}: robot.odometry.method {profile.odometry.method}: not registered'], []
    if method.preset:  # the preset writes what its estimator publishes
        return [], []
    odometry = profile.odometry  # the method's publishes stand under the robot file (wire())
    given = {k: v for k, v in method.publishes.items() if not getattr(odometry, k)}
    profile = replace(profile, odometry=replace(odometry, **given))
    missing = wiring.unwatched_odometry(profile) if profile.odometry.watch else []
    try:
        wiring.check_watched(profile, method.name, method)
    except BringupError as error:
        named = [n for n in missing if n not in str(error)] == []
        if missing and named:
            return [], [f'robot.odometry.{name}' for name in missing]
        return [f'{ROBOT}: {error}'], []
    return [], []


def pending(path: str) -> list[str]:
    """Return the robot file fields of the folder still to be written in (measured, named)."""
    robot = folder_file(path, ROBOT)
    return robot_file_check(robot)[1] if robot else []


def check_folder(path: str, strict: bool = False, allowed=()) -> list[str]:
    """Return the problems of a robot config folder (strict: pending fields count too)."""
    # allowed: (file name, 'node:parameter') entries that restate a default on purpose
    if not os.path.isdir(path):
        return [f'{path}: not a folder']
    problems = []
    try:
        problems += _check(os.path.abspath(path), strict, allowed)
    except BringupError as error:
        problems.append(str(error))
    return [f'{path}: {p}' if not p.startswith(path) else p for p in problems]


def _check(folder: str, strict: bool, allowed) -> list[str]:
    """Return the problems of check_folder() (a broken file raises BringupError)."""
    robot = folder_file(folder, ROBOT)
    if not robot:
        return [f'no {ROBOT}: the robot launch reads it']
    problems, todo = robot_file_check(robot)
    if strict:
        problems += [f'{ROBOT}: {name} is not set' for name in todo]
    from dharma_bringup import launch

    launch.folder_defaults(folder, sim=False)  # bringup.yaml: checked as the launch reads it
    bringup_file = folder_file(folder, BRINGUP)
    sim = sim_files(folder)
    entries = console_entries()
    for name, below in ((STACK, []), (SIM, sim[:2])):
        path = folder_file(folder, name)
        if not path:
            continue
        own = {entry for file, entry in allowed if file == name}
        if entries and (name == STACK or sim):
            problems += [f'{name}: {e}' for e in restated(path, below, own, entries)]
        problems += [f'{name}: {key} (a site\'s tags.json names the tags)'
                     for key in retired_tag_keys(path)]  # fmt: skip
        problems += [f'{name}: {key} is renamed' for key in old_docking_names(path)]
    if entries:
        problems += [
            f'{STACK}: {p}' for p in margin_problems([folder_file(folder, STACK)], entries, robot)
        ]
    problems += [f'{STACK}: {p}' for p in visibility_problems([folder_file(folder, STACK)])]
    merged = bringup.merge_files(sim or [folder_file(folder, STACK)])
    problems += [
        f'no node is called "{n}" (typo?)'
        for n in bringup.unknown_sections(merged, stack.known_sections())
    ]
    return problems + sim_docking_problems(bringup_file, sim)
