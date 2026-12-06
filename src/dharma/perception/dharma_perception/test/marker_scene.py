"""Synthetic camera images of fiducial markers at a known pose (shared by the detector tests)."""

from __future__ import annotations

import numpy as np

K = np.array([[600.0, 0.0, 320.0], [0.0, 600.0, 240.0], [0.0, 0.0, 1.0]])
SIZE = 0.15


def aruco_bitmap(marker_id: int, dictionary: int, pixels: int = 200) -> np.ndarray:
    """Return the black square of a cv2.aruco marker, pixels wide, with no white margin."""
    import cv2

    aruco = cv2.aruco
    table = aruco.getPredefinedDictionary(dictionary)
    if hasattr(aruco, 'generateImageMarker'):
        return aruco.generateImageMarker(table, marker_id, pixels)
    return aruco.drawMarker(table, marker_id, pixels)  # OpenCV < 4.7


def render(bitmap: np.ndarray, rotation: np.ndarray, t: np.ndarray, size: float = SIZE):
    """Return a 640x480 mono8 image of a square bitmap posed in the camera."""
    # the bitmap's own frame: x to its right, y up, z out of the page, origin at its centre
    import cv2

    h, n = size / 2.0, bitmap.shape[0]
    pad = n // 4
    page = cv2.copyMakeBorder(bitmap, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
    corners = np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])
    cam = corners @ rotation.T + t
    pix = (cam @ K.T)[:, :2] / cam[:, 2:3]
    src = np.array([[pad, pad], [pad + n, pad], [pad + n, pad + n], [pad, pad + n]], np.float32)
    warp = cv2.getPerspectiveTransform(src, pix.astype(np.float32))
    return cv2.warpPerspective(page, warp, (640, 480), borderValue=255)


def facing(angle_deg: float = 0.0) -> np.ndarray:
    """The rotation of a page that faces the camera upright, turned about the image y axis."""
    flip = np.diag([1.0, -1.0, -1.0])  # page x right, y up, z toward the camera
    c, s = np.cos(np.radians(angle_deg)), np.sin(np.radians(angle_deg))
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]) @ flip
