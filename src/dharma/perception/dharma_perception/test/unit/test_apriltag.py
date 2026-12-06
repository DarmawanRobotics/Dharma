"""AprilTag families: a printed 36h11 tag gives the camera -> tag transform of apriltag_ros."""

from __future__ import annotations

from types import SimpleNamespace

from marker_scene import SIZE, K, facing, render
import numpy as np
import pytest

from dharma_perception.core.aruco import ArucoConfig, ArucoDetector, corner_refinement
from dharma_utils.io.sites import SiteTag

cv2 = pytest.importorskip('cv2')

# The reference tag 0 of tag36h11 as the AprilTag library prints it (apriltag_to_image in
# AprilRobotics/apriltag apriltag.c, codes and bit layout from tag36h11.c): bit i of the
# 36-bit code, most significant first, is the cell (BIT_X[i], BIT_Y[i]) inside the black
# ring, row BIT_Y counted down from the top of the printed tag, white when set.
CODE_0 = 0x0000000D7E00984B
BIT_X = (1, 2, 3, 4, 5, 2, 3, 4, 3, 6, 6, 6, 6, 6, 5, 5, 5, 4)
BIT_X += (6, 5, 4, 3, 2, 5, 4, 3, 4, 1, 1, 1, 1, 1, 2, 2, 2, 3)
BIT_Y = (1, 1, 1, 1, 1, 2, 2, 2, 3, 1, 2, 3, 4, 5, 2, 3, 4, 3)
BIT_Y += (6, 6, 6, 6, 6, 5, 5, 5, 4, 6, 5, 4, 3, 2, 5, 4, 3, 4)


def tag36h11_0(cell: int = 25) -> np.ndarray:
    """Return the black square of the reference tag 0 (8 x 8 cells), cell pixels per cell."""
    cells = np.zeros((8, 8), dtype=np.uint8)
    for i, (x, y) in enumerate(zip(BIT_X, BIT_Y)):
        if CODE_0 >> (35 - i) & 1:
            cells[y, x] = 255
    return np.kron(cells, np.ones((cell, cell), dtype=np.uint8))


def roll(angle_deg: float) -> np.ndarray:
    """A turn of the page about its own normal (counter-clockwise as the camera sees it)."""
    c, s = np.cos(np.radians(angle_deg)), np.sin(np.radians(angle_deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


@pytest.mark.parametrize('turn', [0.0, 30.0, 120.0])
def test_tag36h11_pose_matches_the_apriltag_convention(turn):
    """apriltag_ros (pose_estimation_method pnp) puts tag x to the right, y up, z out of it."""
    # Its pnp() maps the detection corners p[0..3] to (-s/2, -s/2), (s/2, -s/2), (s/2, s/2),
    # (-s/2, s/2); the AprilTag library orders p[0..3] bottom-left, bottom-right, top-right,
    # top-left of the printed tag. So camera -> tag is the pose of the printed page itself.
    rotation, t = facing(15.0) @ roll(turn), np.array([0.08, -0.04, 1.0])
    image = render(tag36h11_0(), rotation, t)
    found = ArucoDetector(ArucoConfig())
    assert found.set_tags([SiteTag('base_map', id=0, family='tag36h11', size=SIZE)]) == []
    (pose,) = found.detect(image, K, np.zeros(5))
    assert pose.frame == 'base_map' and pose.id == 0
    # a 15 cm tag at 1 m with refined corners: position good to 5 mm, each axis to a few degrees
    assert pose.matrix[:3, 3] == pytest.approx(t, abs=0.005)
    assert np.einsum('ij,ij->j', pose.matrix[:3, :3], rotation) == pytest.approx(1.0, abs=0.01)


@pytest.mark.parametrize('family', ['tag16h5', 'tag25h9', 'tag36h10', 'tag36h11'])
def test_every_apriltag_family_is_supported(family):
    found = ArucoDetector(ArucoConfig())
    assert found.set_tags([SiteTag('a', id=1, family=family, size=SIZE)]) == []
    assert found.frames == ['a']


def test_apriltag_families_refine_corners_with_the_apriltag_method_where_opencv_has_it():
    aruco = SimpleNamespace(CORNER_REFINE_SUBPIX=1, CORNER_REFINE_APRILTAG=3)
    assert corner_refinement(aruco, 'tag36h11') == 3
    assert corner_refinement(aruco, 'aruco_4x4_50') == 1
    assert corner_refinement(SimpleNamespace(CORNER_REFINE_SUBPIX=1), 'tag36h11') == 1


def test_aruco_and_apriltag_tags_are_detected_side_by_side():
    found = ArucoDetector(ArucoConfig())
    found.set_tags(
        [
            SiteTag('base_map', id=0, family='tag36h11', size=SIZE),
            SiteTag('dock_4', id=4, family='aruco_4x4_50', size=SIZE),
        ]
    )
    image = render(tag36h11_0(), facing(), np.array([0.0, 0.0, 1.0]))
    assert [p.frame for p in found.detect(image, K, None)] == ['base_map']
