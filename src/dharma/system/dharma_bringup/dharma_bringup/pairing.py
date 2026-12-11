"""Settings of two nodes that only work together: perception visibility and the known-free rule."""

# With lidar_sector_node visibility.enabled the visibility grid replaces the near-field memory
# and the IMU levels clouds without an odom pose: only the known-free rule on
# perception/safety_unseen (known_free.enabled on control_mux_node and path_follower_node) then
# keeps the robot out of the space no sensor sees. Without visibility the rule has no topic.

from __future__ import annotations

from dharma_bringup import bringup
from dharma_utils.config import dotted

VISIBILITY = ('lidar_sector_node', 'visibility.enabled')
KNOWN_FREE = (
    ('control_mux_node', 'known_free.enabled'),
    ('path_follower_node', 'known_free.enabled'),
)


def visibility_problems(files: list[str]) -> list[str]:
    """Return the mismatches of the files (merged; unset: false) between visibility and rule."""
    merged = bringup.merge_files([f for f in files if f])

    def on(node: str, name: str) -> bool:
        return dotted(merged.get(node, {}).get('ros__parameters', {})).get(name) is True

    visibility = on(*VISIBILITY)
    rules = [f'{node} {name}' for node, name in KNOWN_FREE if on(node, name)]
    if visibility and len(rules) < len(KNOWN_FREE):
        off = [f'{node} {name}' for node, name in KNOWN_FREE if not on(node, name)]
        return [
            f'{VISIBILITY[0]} {VISIBILITY[1]} needs {" and ".join(off)}: the unseen space beside'
            ' the body reads free without the known-free rule'
        ]
    if rules and not visibility:
        return [
            f'{" and ".join(rules)} needs {VISIBILITY[0]} {VISIBILITY[1]}: without'
            ' perception/safety_unseen the rule stays inactive'
        ]
    return []
