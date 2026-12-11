"""The NeuPAN planner for the robot's body: libraries, the DUNE model, the build."""

from __future__ import annotations

import importlib.util
import json
import math
import os

from dharma_neupan.config import NeuPANConfig
from dharma_neupan.geometry import body_vertices

# NeuPAN and what it needs, all optional: pip, not rosdep (README, Install)
LIBRARIES = ('neupan', 'torch', 'cvxpy', 'cvxpylayers', 'ecos')
DEFAULT_MODEL = 's10_dune.pth'
BODY_TOLERANCE_M = 0.01  # the DUNE model's body may differ this much from robot.footprint


def missing_libraries() -> list[str]:
    """Return the Python packages NeuPAN needs that are not installed."""
    return [name for name in LIBRARIES if importlib.util.find_spec(name) is None]


def load_neupan():
    """Return NeuPAN's planner class and torch, or None when either is not installed."""
    try:
        from neupan import neupan
        import torch
    except ImportError:
        return None
    return neupan, torch


def model_dir() -> str:
    """Return the folder of the packaged DUNE models (installed share, else the source tree)."""
    try:
        from ament_index_python.packages import get_package_share_directory

        return os.path.join(get_package_share_directory('dharma_neupan'), 'models')
    except (ImportError, LookupError):  # not installed with colcon: the source tree
        return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'models')


def checkpoint_path(name: str) -> str:
    """Return the DUNE model path: name (a bare file name: a packaged model), else the S10's."""
    name = os.path.expanduser(name)
    if name and os.sep not in name:
        return os.path.join(model_dir(), name)
    return name or os.path.join(model_dir(), DEFAULT_MODEL)


def model_body(path: str) -> dict:
    """Return the body a DUNE model was trained for (its .json beside it), {} without one."""
    meta = os.path.splitext(path)[0] + '.json'
    if not os.path.isfile(meta):
        return {}
    with open(meta, encoding='utf-8') as f:
        return json.load(f)


def model_vertices(path: str, lim):
    """Return the (2, N) body polygon of a model: its own vertices (a hull), else the footprint."""
    vertices = model_body(path).get('vertices')
    if vertices is None:
        return body_vertices(lim.front, lim.rear, lim.half_width)
    import numpy as np

    return np.asarray(vertices, dtype=float).T


def build_planner(cfg: NeuPANConfig, lim):
    """Build the NeuPAN planner for the robot's body and limits (imports torch: slow)."""
    libraries = load_neupan()
    if libraries is None:
        missing = ', '.join(missing_libraries()) or 'neupan does not import'
        raise RuntimeError(f'NeuPAN is not usable here: {missing} (dharma_neupan README)')
    neupan, torch = libraries
    torch.set_num_threads(cfg.threads)
    path = checkpoint_path(cfg.dune_checkpoint)
    if not os.path.isfile(path):
        raise FileNotFoundError(f'no DUNE model {path}: train one (dharma_neupan README)')
    check_body(path, lim)
    vertices = model_vertices(path, lim)  # the polygon DUNE was trained for
    robot = {
        'kinematics': 'omni',
        'vertices': vertices.T.tolist(),
        'max_speed': [float(math.hypot(lim.max_vx, lim.max_vy)), 2.0 * math.pi],
        'max_acce': [float(lim.max_accel), 3.0],
        'name': 'dharma_neupan',
    }
    pan = {
        'iter_num': cfg.iter_num,
        'dune_max_num': cfg.dune_max_num,
        'nrmp_max_num': cfg.nrmp_max_num,
        'dune_checkpoint': path,
        'iter_threshold': cfg.iter_threshold,
    }
    adjust = {
        'q_s': cfg.q_s, 'p_u': cfg.p_u, 'eta': cfg.eta, 'd_max': cfg.d_max, 'd_min': cfg.d_min,
        'ro_obs': cfg.ro_obs, 'bk': cfg.bk,
    }  # fmt: skip
    return neupan(
        receding=cfg.receding,
        step_time=cfg.step_time,
        ref_speed=float(lim.max_vx),
        device='cpu',
        robot_kwargs=robot,
        ipath_kwargs={'curve_style': 'line', 'arrive_threshold': 0.05},
        pan_kwargs=pan,
        adjust_kwargs=adjust,
        train_kwargs={},
        time_print=False,
        collision_threshold=cfg.collision_threshold,
    )


def check_body(path: str, lim):
    """Refuse a DUNE model trained for another body than robot.footprint (its .json beside)."""
    body = model_body(path)
    if not body:
        return  # a model without its body: the operator vouches for it
    want = (lim.front, lim.rear, lim.half_width)
    have = (body['front'], body['rear'], body['half_width'])
    if any(abs(a - b) > BODY_TOLERANCE_M for a, b in zip(want, have)):
        raise ValueError(
            f'DUNE model {path} was trained for front/rear/half_width {have}, robot.footprint is'
            f' {want}: train a model for this body (dharma_neupan README)'
        )
