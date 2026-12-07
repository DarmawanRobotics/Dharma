"""ArUco and AprilTag detection with OpenCV 4.2 to 4.7+, as camera -> tag transforms."""

from __future__ import annotations

from dataclasses import dataclass
import re
from typing import Iterable

import numpy as np

from dharma_utils.config import param

ENCODINGS = ('mono8', 'rgb8', 'bgr8', 'rgba8', 'bgra8')
# OpenCV marker frame -> stack tag frame. OpenCV's AprilTag dictionaries hold the printed tags
# turned by 180 degrees, so for them this is apriltag_ros's frame: x right, y up, z out of the
# printed tag (test_tag36h11_pose_matches_the_apriltag_convention).
TO_STACK = np.diag([-1.0, -1.0, 1.0, 1.0])


@dataclass(frozen=True)
class ArucoConfig:
    """aruco_detector_node parameters (the markers come from site/tags)."""

    max_distance: float = param(
        6.0, min=0.1, max=50.0, unit='m', doc='poses further than this are dropped'
    )


def dictionary_name(family: str) -> str | None:
    """Return the cv2.aruco dictionary of a neutral family name (None: not supported)."""
    if family in ('tag16h5', 'tag25h9', 'tag36h10', 'tag36h11'):
        return f'DICT_APRILTAG_{family[3:]}'
    if family == 'aruco_original':
        return 'DICT_ARUCO_ORIGINAL'
    if family == 'aruco_mip_36h12':
        return 'DICT_ARUCO_MIP_36h12'
    match = re.fullmatch(r'aruco_(\d)x\1_(\d+)', family)
    return f'DICT_{match[1]}X{match[1]}_{match[2]}' if match else None


def corner_refinement(aruco, family: str) -> int:
    """Return the cv2.aruco corner refinement for a family: AprilTag edges, else sub-pixel."""
    if family.startswith('tag') and hasattr(aruco, 'CORNER_REFINE_APRILTAG'):
        return aruco.CORNER_REFINE_APRILTAG
    return aruco.CORNER_REFINE_SUBPIX


@dataclass(frozen=True)
class MarkerPose:
    """One detected marker: id, its TF frame and the 4x4 camera -> tag transform."""

    id: int
    frame: str
    matrix: np.ndarray


def to_gray(data: bytes, width: int, height: int, step: int, encoding: str) -> np.ndarray:
    """Return a mono8 image from raw sensor_msgs/Image data (ValueError: unsupported)."""
    if encoding not in ENCODINGS:
        raise ValueError(f'unsupported encoding {encoding!r}, use one of {ENCODINGS}')
    channels = {'mono8': 1, 'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}[encoding]
    rows = np.frombuffer(bytes(data), dtype=np.uint8).reshape(height, step)
    img = rows[:, : width * channels].reshape(height, width, channels).astype(np.float32)
    if channels == 1:
        return img[:, :, 0].astype(np.uint8)
    r, g, b = (0, 1, 2) if encoding.startswith('rgb') else (2, 1, 0)
    gray = 0.299 * img[:, :, r] + 0.587 * img[:, :, g] + 0.114 * img[:, :, b]
    return np.clip(gray + 0.5, 0, 255).astype(np.uint8)


class ArucoDetector:
    """Detect the declared markers and estimate their poses (needs cv2 with aruco)."""

    def __init__(self, config: ArucoConfig):
        import cv2  # imported here: a node without markers configured needs no OpenCV

        self.cv2, self.config = cv2, config
        self._families: dict = {}  # family -> (detect function, {id: (frame, size)})
        self._dictionaries: dict = {}  # cv2 dictionary name -> detect function, kept
        self.has_tags = False

    def set_tags(self, tags: Iterable) -> list[str]:
        """Replace the marker table with the declared tags; return why tags were skipped."""
        families, skipped = {}, []
        for tag in tags:
            problem = self._problem(tag, families)
            if problem:
                skipped.append(f'{tag.frame}: {problem}')
                continue
            entry = families.setdefault(tag.family, (self._detector(tag.family), {}))
            entry[1][int(tag.id)] = (tag.frame, float(tag.size))
        self._families, self.has_tags = families, True
        return skipped

    @property
    def frames(self) -> list[str]:
        """Return the frames of the marker table, sorted."""
        return sorted(f for _, markers in self._families.values() for f, _ in markers.values())

    def _problem(self, tag, families: dict) -> str:
        if tag.id < 0 or not tag.family or not tag.size > 0.0:
            return 'needs id, family and size'
        name = dictionary_name(tag.family)
        if name is None or not hasattr(self.cv2.aruco, name):
            return f'family {tag.family!r} is not supported by this detector'
        if int(tag.id) in families.get(tag.family, (None, {}))[1]:
            return f'id {tag.id} of {tag.family} is declared twice'
        return ''

    def _detector(self, family: str):
        name = dictionary_name(family)
        if name not in self._dictionaries:
            aruco = self.cv2.aruco
            dictionary = aruco.getPredefinedDictionary(getattr(aruco, name))
            modern = hasattr(aruco, 'ArucoDetector')  # OpenCV 4.7+
            params = aruco.DetectorParameters() if modern else aruco.DetectorParameters_create()
            params.cornerRefinementMethod = corner_refinement(aruco, family)
            if modern:
                detector = aruco.ArucoDetector(dictionary, params)
                self._dictionaries[name] = detector.detectMarkers
            else:
                self._dictionaries[name] = lambda img, d=dictionary: aruco.detectMarkers(
                    img, d, parameters=params
                )
        return self._dictionaries[name]

    def detect(self, gray: np.ndarray, camera_matrix, distortion) -> list[MarkerPose]:
        """Return the poses of the declared markers seen in a mono8 image."""
        k = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
        d = np.asarray(distortion if distortion is not None else [], dtype=np.float64)
        out, far = [], self.config.max_distance
        for detect, markers in self._families.values():
            corners, ids, _ = detect(gray)
            if ids is None:
                continue
            for marker_corners, marker_id in zip(corners, ids.reshape(-1)):
                entry = markers.get(int(marker_id))
                if entry is None:
                    continue
                matrix = self._pose(np.asarray(marker_corners).reshape(4, 2), entry[1], k, d)
                if matrix is not None and np.linalg.norm(matrix[:3, 3]) <= far:
                    out.append(MarkerPose(int(marker_id), entry[0], matrix))
        return out

    def _pose(self, corners: np.ndarray, size: float, k, d) -> np.ndarray | None:
        cv2, h = self.cv2, size / 2.0
        # corner order of the detector: top-left, top-right, bottom-right, bottom-left
        obj = np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])
        ok, rvec, tvec = cv2.solvePnP(obj, corners.astype(np.float64), k, d,
                                      flags=cv2.SOLVEPNP_IPPE_SQUARE)  # fmt: skip
        t = np.asarray(tvec, dtype=float).reshape(3)
        if not ok or not np.all(np.isfinite(t)) or t[2] <= 0.0:
            return None
        m = np.eye(4)
        m[:3, :3], _ = cv2.Rodrigues(rvec)
        m[:3, 3] = t
        return m @ TO_STACK
