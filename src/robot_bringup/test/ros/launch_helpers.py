"""Helpers of the launch tests: the launch files as modules, their includes and arguments."""

from __future__ import annotations

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

from robot_bringup import bringup, launch_utils

ROOT = Path(__file__).resolve().parents[2]
# Every measured field set; the template's config/robot.yaml has none, so it does not launch.
MEASURED_ROBOT = str(ROOT / 'test' / 'measured_robot.yaml')
# dharma_health's defaults as the stub share serves them (config/health_params.yaml).
HEALTH = {
    'sensors': {'topics': ['/livox/lidar:5.0', '/Odometry:8.0']},
    'degradation': {'rules': ['sensor:/livox/lidar=0.5', 'sensor:/Odometry=0.5', 'tf:*=0.5']},
}
STUB = """from launch import LaunchDescription


def generate_launch_description():
    return LaunchDescription([])
"""


def load_launch(name: str):
    """Import launch/<name> as a module."""
    module_name = name.split('.', maxsplit=1)[0]
    spec = importlib.util.spec_from_file_location(module_name, ROOT / 'launch' / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


real_share = launch_utils.get_package_share_directory


# The robot file context() passes by default; the packages fixture sets today's robot.
DEFAULT = {'robot_params': MEASURED_ROBOT}


def context(**arguments) -> LaunchContext:
    """Return a launch context with the declared defaults of robot.launch.py and arguments."""
    ctx = LaunchContext()
    defaults = {n: default for n, (_, default, _) in launch_utils.ARGUMENTS.items()}
    defaults['robot_params'] = DEFAULT['robot_params']
    ctx.launch_configurations.update({**defaults, **arguments})
    return ctx


def includes(actions) -> list:
    """Return the package launch files the actions include, in order."""
    out = []
    for group in (a for a in actions if isinstance(a, GroupAction)):
        for sub in group.get_sub_entities():
            if isinstance(sub, IncludeLaunchDescription):
                source = sub.launch_description_source
                source.get_launch_description(LaunchContext())
                out.append(Path(source.location).parent.parent.name)
    return out


def visible_arguments(group: GroupAction, caller: dict) -> set:
    """Return the caller's launch configurations the include of a group still sees."""
    ctx = LaunchContext()
    ctx.launch_configurations.update(caller)
    for sub in group.get_sub_entities():
        if isinstance(sub, IncludeLaunchDescription):
            return set(caller) & set(ctx.launch_configurations)
        if 'LaunchConfiguration' in type(sub).__name__:  # push, reset, unset (not environment)
            sub.visit(ctx)
    raise AssertionError('no include')


def text(value) -> str:
    """Return the text of a launch argument name or value."""
    return perform_substitutions(LaunchContext(), normalize_to_list_of_substitutions(value))


def include_arguments(actions, package: str = '') -> dict:
    """Return the arguments of a package's include; no package: of the first include."""
    for group in (a for a in actions if isinstance(a, GroupAction)):
        for sub in group.get_sub_entities():
            if isinstance(sub, IncludeLaunchDescription):
                source = sub.launch_description_source
                source.get_launch_description(LaunchContext())
                if not package or Path(source.location).parent.parent.name == package:
                    return {text(k): text(v) for k, v in sub.launch_arguments}
    raise AssertionError(f'no include of {package or "a package"}')


def merged_parameters(actions) -> dict:
    """Return the merged parameter file passed to the package launches."""
    return bringup.load_params(include_arguments(actions)['params_file'])
