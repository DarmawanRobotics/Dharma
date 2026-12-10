"""The body and the space close to it: distances, and the band no head sees beside the body."""

# visibility.body_band: a robot whose heads cannot see the floor right beside its body (an S10:
# two hemisphere LiDARs ahead and behind leave the strip |x| < 0.22 m out of view, the masks
# close the low diagonals) would read unseen there for ever, and the known-free rule would
# refuse every turn in place. Unseen space within body_band of the body is skipped instead
# (known free), and the side cameras' obstacles fill it (side_camera.*, core.side_camera).

from __future__ import annotations

from typing import Callable

import numpy as np

from dharma_utils.robot import Footprint


def body_distance(xy: np.ndarray, body: Footprint, parts: np.ndarray) -> np.ndarray:
    """Return the distance (m) of (N, 2) base xy from the body box or its nearest part (0: on)."""
    p = np.asarray(xy, dtype=float).reshape(-1, 2)
    x, y = p[:, 0], p[:, 1]
    dx = np.maximum(np.maximum(x - body.front, -body.rear - x), 0.0)
    dy = np.maximum(np.abs(y) - body.half_width, 0.0)
    d = np.hypot(dx, dy)
    for x0, x1, y0, y1 in np.asarray(parts, dtype=float).reshape(-1, 4):
        dx = np.maximum(np.maximum(x0 - x, x - x1), 0.0)
        dy = np.maximum(np.maximum(y0 - y, y - y1), 0.0)
        d = np.minimum(d, np.hypot(dx, dy))
    return d


def near_body(
    body: Footprint, parts: np.ndarray, band: float
) -> Callable[[np.ndarray], np.ndarray]:
    """Return a test of (N, 2) base xy: True within band (m) of the body or a part."""

    def test(xy: np.ndarray) -> np.ndarray:
        return body_distance(xy, body, parts) <= band

    return test
