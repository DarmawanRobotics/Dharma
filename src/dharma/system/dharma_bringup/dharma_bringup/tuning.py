"""The robot's tuning file: what the app set to keep (dharma_bridge field_size), read at start."""

from __future__ import annotations

import os

from dharma_bringup import bringup, params

TUNING_FILE = '~/.dharma/tuning.yaml'  # written by dharma_bridge field_size: tuned on the robot
TUNING_ENV = 'DHARMA_TUNING_FILE'  # another path, or empty for none


def tuning_file(sim: bool) -> tuple:
    """Return (the robot's tuning file or '', a warning per value it sets or why it is unread)."""
    # What the app set to keep (dharma_bridge field_size): on top of the folder's files, below
    # params_file. The simulator reads none. Every value is announced: a smaller field is never
    # silent. A broken file is skipped: the robot starts with its profile.
    if sim:
        return '', []
    path = os.path.expanduser(os.environ.get(TUNING_ENV, TUNING_FILE).strip())
    if not path or not os.path.isfile(path):
        return '', []
    try:
        data = params.node_sections(bringup.load_params(path))
    except bringup.BringupError as error:
        return '', [f'tuning file ignored: {error}']
    found = [
        f'tuning {path}: {node} {name} = {value}'
        for node, section in data.items()
        for name, value in params.flat(section['ros__parameters']).items()
    ]
    return path, found
