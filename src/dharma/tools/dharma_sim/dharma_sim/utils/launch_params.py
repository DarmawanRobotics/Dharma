"""Launch argument overrides that win over the package defaults file on every distro."""

from __future__ import annotations

import tempfile

import yaml


def node_overrides(node: str, values: dict) -> list:
    """
    Return the `parameters` entries that apply values over the package defaults of node.

    launch_ros writes a dict under `/**`, and Foxy applies entries under the node's name over
    `/**` ones whatever the file order, so a launch argument would lose against the defaults
    file. The values are also written under the node's name (the key of the defaults file);
    the dict stays for a node pushed into a namespace. No values: [].
    """
    if not values:
        return []
    with tempfile.NamedTemporaryFile(
        'w', prefix=f'{node}_overrides_', suffix='.yaml', delete=False
    ) as f:
        yaml.safe_dump({node: {'ros__parameters': dict(values)}}, f)
    return [f.name, dict(values)]
