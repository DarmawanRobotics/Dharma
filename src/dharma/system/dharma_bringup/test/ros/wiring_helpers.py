"""The launch of the stub product with the installed estimator presets and health defaults."""

from __future__ import annotations

from pathlib import Path
import shutil

from launch import LaunchContext
from launch.actions import GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

from dharma_bringup import bringup, launch_utils, params, stack
from dharma_bringup import launch as product_launch

PRODUCT = 'my_bringup'  # a stub product: its config/ is test/product/config
PRODUCT_ROOT = Path(__file__).resolve().parents[1] / 'product'
DATA = Path(__file__).resolve().parents[1] / 'unit' / 'data'
ROBOT = PRODUCT_ROOT / 'config' / 'robot.yaml'
STUB = """from launch import LaunchDescription


def generate_launch_description():
    return LaunchDescription([])
"""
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
        return str(target)

    return share


def text(value) -> str:
    """Return the text of a launch argument name or value."""
    return perform_substitutions(LaunchContext(), normalize_to_list_of_substitutions(value))


def run(description, **arguments) -> list:
    """Return the actions of a launch description for its declared defaults and arguments."""
    ctx = LaunchContext()
    declared = {a.name: text(a.default_value) for a in description.get_launch_arguments()}
    ctx.launch_configurations.update({**declared, **arguments})
    setup = [e for e in description.entities if isinstance(e, OpaqueFunction)]
    return setup[0].execute(ctx)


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
