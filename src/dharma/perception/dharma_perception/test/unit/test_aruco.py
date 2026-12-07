"""ArUco detection and pose on a synthetic camera image (needs OpenCV with aruco)."""

from __future__ import annotations

from marker_scene import SIZE, K, aruco_bitmap, facing, render
import numpy as np
import pytest

from dharma_perception.core.aruco import ArucoConfig, ArucoDetector, to_gray
from dharma_utils.io.sites import SiteTag

cv2 = pytest.importorskip('cv2')
DOCK = SiteTag('dock_4', id=4, family='aruco_4x4_50', size=SIZE)


def marker(marker_id: int, angle_deg: float = 0.0, t=(0.0, 0.0, 1.0)) -> np.ndarray:
    bitmap = aruco_bitmap(marker_id, cv2.aruco.DICT_4X4_50)
    return render(bitmap, facing(angle_deg), np.asarray(t))


def detector(*tags: SiteTag, **config) -> ArucoDetector:
    out = ArucoDetector(ArucoConfig(**config))
    out.set_tags(tags)
    return out


def test_without_tags_nothing_is_detected():
    bare = ArucoDetector(ArucoConfig())
    assert not bare.has_tags
    assert bare.detect(marker(4), K, None) == []


def test_id_4_of_aruco_4x4_50_gives_its_frame_in_the_stack_convention():
    t = np.array([0.10, -0.05, 1.2])
    poses = detector(DOCK).detect(marker(4, 20.0, t), K, np.zeros(5))
    assert len(poses) == 1 and poses[0].frame == 'dock_4' and poses[0].id == 4
    m = poses[0].matrix
    assert m[:3, 3] == pytest.approx(t, abs=0.005)  # refined corners: good to 5 mm
    z = m[:3, 2]  # normal toward the viewer (the camera looks along +z)
    # a 15 cm marker at 1.2 m: its normal is good to a few degrees (docking smooths it)
    assert z[2] < -0.9 and z[0] == pytest.approx(-np.sin(np.radians(20.0)), abs=0.08)
    assert m[0, 0] < -0.9 and m[1, 1] > 0.9  # x to the viewer's left, y down


def test_the_declared_size_scales_the_distance():
    half = SiteTag('dock_4', id=4, family='aruco_4x4_50', size=SIZE / 2.0)
    (pose,) = detector(half).detect(marker(4, t=(0.0, 0.0, 1.0)), K, None)
    assert pose.matrix[2, 3] == pytest.approx(0.5, abs=0.01)


def test_a_second_table_replaces_the_first():
    found = detector(DOCK)
    found.set_tags([SiteTag('base_map', id=7, family='aruco_4x4_50', size=SIZE)])
    assert found.frames == ['base_map']
    assert found.detect(marker(4), K, None) == []
    (pose,) = found.detect(marker(7), K, None)
    assert pose.frame == 'base_map'
    found.set_tags([])
    assert found.has_tags and found.detect(marker(7), K, None) == []


def test_undeclared_ids_and_far_markers_are_dropped():
    assert detector(DOCK).detect(marker(7), K, None) == []
    assert detector(DOCK, max_distance=0.5).detect(marker(4), K, None) == []


def test_incomplete_or_unknown_tags_are_skipped_and_named():
    found = ArucoDetector(ArucoConfig())
    skipped = found.set_tags(
        [
            DOCK,
            SiteTag('no_id', family='aruco_4x4_50', size=SIZE),
            SiteTag('no_size', id=1, family='aruco_4x4_50'),
            SiteTag('no_family', id=2, size=SIZE),
            SiteTag('odd_family', id=3, family='qr_code', size=SIZE),
            SiteTag('twin', id=4, family='aruco_4x4_50', size=SIZE),
        ]
    )
    assert [s.split(':')[0] for s in skipped] == [
        'no_id',
        'no_size',
        'no_family',
        'odd_family',
        'twin',
    ]
    (pose,) = found.detect(marker(4), K, None)
    assert pose.frame == 'dock_4'


def test_to_gray_reads_ros_encodings_with_row_padding():
    rgb = np.zeros((2, 3, 3), dtype=np.uint8)
    rgb[..., 1] = 200  # green
    padded = np.zeros((2, 12), dtype=np.uint8)
    padded[:, :9] = rgb.reshape(2, 9)
    gray = to_gray(padded.tobytes(), 3, 2, 12, 'rgb8')
    assert gray.shape == (2, 3) and int(gray[0, 0]) == round(0.587 * 200)
    assert to_gray(np.full(6, 9, np.uint8).tobytes(), 3, 2, 3, 'mono8').max() == 9
    with pytest.raises(ValueError, match='unsupported'):
        to_gray(b'', 1, 1, 2, 'mono16')
