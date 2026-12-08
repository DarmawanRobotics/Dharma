"""The hub's example robot config folder (robots/example) and dharma_bringup's launch files."""

from __future__ import annotations

from pathlib import Path

import pytest

PACKAGE_ROOT = Path(__file__).resolve().parents[2]  # dharma_bringup
EXAMPLE = PACKAGE_ROOT.parents[3] / 'robots' / 'example'  # the hub: src/dharma/system/<package>


def example() -> Path:
    """Return robots/example; skip where the stack runs without the hub (a copy of src/dharma)."""
    if not (EXAMPLE / 'robot.yaml').is_file():
        pytest.skip(f'{EXAMPLE} is not here: the example checks run in the hub')
    return EXAMPLE
