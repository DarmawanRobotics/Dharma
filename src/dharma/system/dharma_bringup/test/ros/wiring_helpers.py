"""The launch of the stub product with the installed estimator presets and health defaults."""

from __future__ import annotations

from pathlib import Path
import shutil

from launch import LaunchContext
from launch.actions import GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from stub_product import PRODUCT, PRODUCT_ROOT, SIM_STACK, STUB

from dharma_bringup import bringup, launch_utils, params, stack
from dharma_bringup import launch as product_launch

DATA = Path(__file__).resolve().parents[1] / 'unit' / 'data'
ROBOT = PRODUCT_ROOT / 'config' / 'robot.yaml'
HEALTH_FILE = ('dharma_health', 'health_params.yaml')
real_share = launch_utils.get_package_share_directory


def serve(root: Path):
    """Return share(package, *path): the stub product, stub launches, installed presets."""

    def share(package, *path):
        if package == PRODUCT:
            return str(PRODUCT_ROOT.joinpath(*path))
        target = root / 'share' / package / Path(*path)
        target.parent.mkdir(parents=True, exist_ok=True)
        if package.startswith('dharma_') and target.suffix == '.py':
            target.write_text(STUB)
        # The installed estimator presets and dharma_health's defaults, as the launch reads them.
        real = 'presets' in path or (package, target.name) == HEALTH_FILE
        installed = Path(real_share(package)).joinpath(*path) if real else None
        if installed is not None and installed.is_file() and not target.exists():  # kept edits
            shutil.copy(installed, target)
        if package == stack.SIM[0] and target.name == 'robot.yaml':  # the simulated robot
            shutil.copy(ROBOT, target)
        if (package, *path) == SIM_STACK and not target.exists():
            target.write_text('{}\n')
        return str(target)

    return share


def text(value) -> str:
    """Return the text of a launch argument name or value."""
    return perform_substitutions(LaunchContext(), normalize_to_list_of_substitutions(value))


def run(description, **arguments) -> list:
    """Return the actions of a launch description run with arguments (as on the command line)."""
    # In order, as ros2 launch does: the config argument, the folder's defaults, the declared
    # defaults, then the setup, whose actions are returned.
    ctx = LaunchContext()
    ctx.launch_configurations.update(arguments)
    actions = []
    for entity in description.entities:
        result = entity.visit(ctx)
        if isinstance(entity, OpaqueFunction):
            actions = result or []
    return actions


def robot(**arguments) -> list:
    """Return the actions of the stub product's robot launch."""
    return run(product_launch.robot(PRODUCT), **arguments)


def sim(**arguments) -> list:
    """Return the actions of the stub product's simulator launch."""
    return run(product_launch.sim(PRODUCT), **arguments)


def notes(actions) -> list:
    """Return the logged lines of the actions."""
    return [text(a.msg) for a in actions if isinstance(a, LogInfo)]


def include_arguments(actions, package: str) -> dict:
    """Return the launch arguments of a package's include."""
    for group in (a for a in actions if isinstance(a, GroupAction)):
        for sub in group.get_sub_entities():
            if isinstance(sub, IncludeLaunchDescription):
                source = sub.launch_description_source
                source.get_launch_description(LaunchContext())
                if Path(source.location).parent.parent.name == package:
                    return {text(k): text(v) for k, v in sub.launch_arguments}
    raise AssertionError(f'no include of {package}')


def written_parameters(actions) -> dict:
    """Return the merged parameter file passed to the package launches, as written."""
    return bringup.load_params(include_arguments(actions, 'dharma_health')['params_file'])


def merged_parameters(actions) -> dict:
    """Return the merged parameter file with one section per node, keyed by its bare name."""
    return params.node_sections(written_parameters(actions))


def health(actions) -> dict:
    """Return the health monitor's parameters of the merged parameter file."""
    return merged_parameters(actions)[stack.HEALTH_NODE]['ros__parameters']
