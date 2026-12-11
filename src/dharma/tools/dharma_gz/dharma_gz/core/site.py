"""The trial site of the mall world and the stack overlay of a Gazebo run (pure)."""

from __future__ import annotations

import os

import yaml

SPAWN = (-16.0, 0.0)  # world xy of the robot at start: the map origin (assume_start_origin)
SPACING = 0.2  # m between route points, as the route recorder keeps them


def _line(x0: float, y0: float, x1: float, y1: float, yaw_deg: float) -> list:
    """Return route points from (x0, y0) to (x1, y1) (map frame) every SPACING."""
    n = max(1, round(max(abs(x1 - x0), abs(y1 - y0)) / SPACING))
    return [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, yaw_deg) for i in range(n + 1)]


def routes() -> dict:
    """Return the trial routes of the mall world, map frame (the robot starts at its origin)."""
    sx, _ = SPAWN
    aisle = _line(-15.0 - sx, 0.0, 15.0 - sx, 0.0, 0.0)  # through the 1.0 m gap at x 5
    out = _line(-15.0 - sx, -3.0, 15.0 - sx, -3.0, 0.0)  # past bench_1 and pillar p2
    back = _line(15.0 - sx, 3.0, -15.0 - sx, 3.0, 180.0)  # past bench_2 and pillars p1, p3
    loop = out + _line(15.0 - sx, -2.8, 15.0 - sx, 2.8, 90.0) + back
    loop += _line(-15.0 - sx, 2.8, -15.0 - sx, -2.8, -90.0)
    return {'aisle': aisle, 'loop': loop}


def write_site(sites_dir: str, site: str = 'mall') -> str:
    """Write the site's routes (kept when they are there already); return the site root."""
    root = os.path.join(os.path.expanduser(sites_dir), site)
    os.makedirs(os.path.join(root, 'routes'), exist_ok=True)
    for name, points in routes().items():
        path = os.path.join(root, 'routes', f'{name}.csv')
        if os.path.exists(path):
            continue
        with open(path, 'w') as f:
            f.write('x,y,yaw_deg,dwell_sec\n')
            f.writelines(f'{x:.3f},{y:.3f},{yaw:.1f},0.0\n' for x, y, yaw in points)
    return root


def overlay(config_dir: str, extra: dict | None = None) -> dict:
    """Return the params_file of a Gazebo run of the S10 folder config_dir."""
    masks = [os.path.join(config_dir, 'visibility', f'{h}.npz')
             for h in ('front_lidar_link', 'back_lidar_link')]  # fmt: skip
    sections = {
        # no dock, no charge program: localize at the start pose (the map origin)
        'localization_node': {'dock.enabled': False, 'assume_start_origin': True},
        # the folder names the masks under the robot's home (~/dharma_robots/s10)
        'lidar_sector_node': {'visibility.masks': masks, 'side_camera.enabled': False},
        # the robot's own tuning.yaml (2026-12-11), which a run on the robot reads on top
        'control_mux_node': {'field.margin': 0.2, 'field.remote_margin': 0.2},
        'path_follower_node': {'control_rate': 10.0, 'speed.smoothing': 0.75},
        'fastlio_mapping_node': {
            'point_filter_num': 4,
            'max_iteration': 3,
            'mp_threads': 3,
            'publish.scan_bodyframe_pub_en': False,
        },
        'path_loader_node': {'republish_sec': 0.0},
    }
    for node, values in (extra or {}).items():
        sections.setdefault(node, {}).update(values)
    return {f'/**/{node}': {'ros__parameters': values} for node, values in sections.items()}


def write_overlay(path: str, config_dir: str, extra: dict | None = None) -> str:
    """Write overlay() as a YAML parameter file; return its path."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        yaml.safe_dump(overlay(config_dir, extra), f, sort_keys=False)
    return path
