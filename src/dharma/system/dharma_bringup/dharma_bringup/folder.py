"""The robot config folder of robot() and sim(): config:=, its files and its sites/."""

# A folder holds robot.yaml (the robot launch reads it), bringup.yaml (argument defaults),
# stack.yaml (per-node overrides), sim.yaml (the simulator's) and sites/; only robot.yaml is
# needed, and only by robot(). A name without a path separator that is no folder here is a
# package instead: its share's config/ is the folder (a product made from the former template).

from __future__ import annotations

import os

from dharma_bringup.bringup import BringupError

CONFIG = 'config'  # the launch argument
CONFIG_ENV = 'DHARMA_ROBOT_CONFIG'  # its default
CONFIG_TEXT = (
    'robot config folder: robot.yaml, bringup.yaml, stack.yaml, sim.yaml, sites/ '
    f'(default: {CONFIG_ENV})'
)


def config_folder(value: str) -> str:
    """Return the robot config folder config:= names: absolute, a package name, or ''."""
    # A folder with robot.yaml wins; then a bare name that is a built package (a folder of that
    # name without robot.yaml, e.g. the package's source in the working directory, does not
    # hide it); then any folder (sim needs no robot.yaml). Else the error names both meanings.
    value = os.path.expanduser(str(value).strip())
    if not value:
        return ''
    path = os.path.abspath(value)
    if os.path.isfile(os.path.join(path, 'robot.yaml')):
        return path
    bare = os.sep not in value and not value.startswith('.')
    if bare and _built(value):
        return value
    if os.path.isdir(path):
        return path
    package = f' and package {value!r} is not built in this workspace' if bare else ''
    raise BringupError(f'{CONFIG}:={value}: no robot config folder {path}{package}')


def _built(package: str) -> bool:
    """Return whether package is installed (its share directory exists)."""
    from dharma_bringup import launch_utils  # its share(), which the tests replace

    try:
        return os.path.isdir(launch_utils.share(package))
    except BringupError:
        return False


def config_file(config: str, name: str) -> str:
    """Return a file of the robot config folder; '' when the folder is unset or lacks it."""
    from dharma_bringup import launch_utils  # its share(), which the tests replace

    if not config:
        return ''
    if os.path.isabs(config):
        path = os.path.join(config, name)
    else:
        path = launch_utils.share(config, 'config', name)
    return path if os.path.isfile(path) else ''


def config_sites(config: str) -> str:
    """Return the sites/ directory of the robot config folder; '' when it has none."""
    path = os.path.join(config, 'sites') if os.path.isabs(config) else ''
    return path if path and os.path.isdir(path) else ''


def robot_file(config: str, sim: bool) -> str:
    """Return the robot file without robot_params: the folder's, or the simulated robot's."""
    # dharma_sim's simulated robot has every measured field, so the simulator runs on it before
    # the robot is measured.
    from dharma_bringup import launch_utils, stack

    if sim:
        return launch_utils.share(stack.SIM[0], 'config', 'robot.yaml')
    path = config_file(config, 'robot.yaml')
    if path:
        return path
    if not config:
        raise BringupError(
            f'{CONFIG}:=<folder> (or {CONFIG_ENV}) is not set: the robot launch reads robot.yaml '
            'of the robot config folder (or robot_params:=<file>)'
        )
    raise BringupError(f'{CONFIG}:={config} has no robot.yaml')
