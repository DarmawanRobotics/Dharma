"""The dock is the site's tag with the role dock: docking_node has no tag.frame parameter."""

from __future__ import annotations

import ast
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def config_source() -> Path:
    """Return docking_node's configuration module, wherever dharma_navigation sits in src."""
    (found,) = (ROOT / 'src' / 'dharma').glob('**/dharma_navigation/core/config/docking.py')
    return found


def tag_fields() -> set[str]:
    """Return the fields of TagConfig, the tag.* parameters of docking_node."""
    tree = ast.parse(config_source().read_text(encoding='utf-8'))
    (tag,) = [n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'TagConfig']
    return {n.target.id for n in tag.body if isinstance(n, ast.AnnAssign)}


def test_the_dock_tag_comes_from_the_site_not_a_frame_parameter():
    # dharma_navigation #22 removed tag.frame; the dock frame comes from site/tags.
    fields = tag_fields()
    assert 'normal_axis' in fields, 'TagConfig was not read'
    assert 'frame' not in fields
