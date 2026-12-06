"""Shell variables for scripts/tmux/robot.yaml: the files and estimator robot.launch.py uses."""

# python3 -m robot_bringup.tmux [name:=value ...]  ->  BRINGUP_ARGS=... ODOMETRY_ARGS=... (eval)
# The names are robot.launch.py's arguments; an unset one comes from the environment as the
# launch takes it (ROBOT_NS, ODOMETRY, SITE, SITES_DIR). The launch's notes go to stderr.

from __future__ import annotations

import os
import shlex
import sys

from robot_bringup import bringup, launch_utils, stack


def arguments(pairs: list[str]):
    """Return arg(name) -> the 'name:=value' pair, else the environment, else the default."""
    values = {}
    for name, (variable, default, _) in launch_utils.ARGUMENTS.items():
        values[name] = os.environ.get(variable, default) if variable else default
    for pair in pairs:
        name, sep, value = pair.partition(':=')
        if not sep or name not in values:
            raise bringup.BringupError(f'{pair}: expected <argument>:=<value> of robot.launch.py')
        values[name] = value
    return values.get


def exports(arg) -> tuple[list[str], list[str]]:
    """Return (shell assignments, launch notes) of the files and estimator robot.launch.py uses."""
    options, notes = launch_utils.resolve(arg)
    shared = stack.common(options)
    odometry = next(i for i in stack.compose(options) if i.package == 'dharma_odometry')
    own = {k: v for k, v in odometry.arguments.items() if k not in shared}
    files = {k: shared[k] for k in ('robot_params', 'params_file')}
    lines = [
        f'BRINGUP_ARGS={shlex.quote(" ".join(f"{k}:={v}" for k, v in files.items()))}',
        f'ODOMETRY_ARGS={shlex.quote(" ".join(f"{k}:={v}" for k, v in own.items()))}',
    ]
    return lines, [''.join(part.text for part in note.msg) for note in notes]


def main(argv: list[str] | None = None) -> int:
    """Print the assignments; a robot file the launch refuses prints the reason and fails."""
    argv = sys.argv[1:] if argv is None else argv
    try:
        lines, notes = exports(arguments(argv))
    except bringup.BringupError as error:
        print(f'robot_bringup: {error}', file=sys.stderr)
        return 1
    for note in notes:
        print(note, file=sys.stderr)
    print('\n'.join(lines))
    return 0


if __name__ == '__main__':
    sys.exit(main())
