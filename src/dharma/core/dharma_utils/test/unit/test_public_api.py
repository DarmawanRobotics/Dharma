from __future__ import annotations

from dharma_utils.grid import GridSpec
import dharma_utils.io as dio
import dharma_utils.math as dmath
from dharma_utils.math import LegacyGenerator, Pose2D
from dharma_utils.safety import SectorPoints

# Every name here has a caller in the stack (tests of other repositories count); names without
# one were removed (worklist T9).
MATH_EXPORTS = {
    'Cusum', 'Ema', 'Hold', 'LegacyGenerator', 'Pose2D', 'RateMeter', 'SlewLimiter',
    'angle_diff', 'arc_lengths', 'chi2_threshold', 'circular_std', 'clamp', 'clamp_abs',
    'compose', 'default_rng', 'default_rngs', 'finite', 'flatten', 'inverse', 'make_transform',
    'planar_transform', 'polar_to_xy', 'quat_from_matrix', 'quat_from_rpy', 'quat_from_yaw',
    'quat_normalize', 'quat_to_matrix', 'rotation_aligning', 'rpy_from_quat', 'tilt_of',
    'transform_parts', 'transform_points', 'wrap_angle', 'wrap_angles', 'yaw_from_quat', 'yaw_of',
}  # fmt: skip


def test_math_exports():
    assert set(dmath.__all__) == MATH_EXPORTS
    assert all(hasattr(dmath, name) for name in MATH_EXPORTS)


def test_members_without_a_caller_are_gone():
    assert not hasattr(GridSpec, 'size_m')
    assert 'permutation' not in vars(LegacyGenerator)  # numpy's own reaches it through
    assert 'shuffle' not in vars(LegacyGenerator)  # __getattr__ like every other name


def test_members_with_a_caller_elsewhere_stay():
    # dharma_localization's tests call Pose2D.from_array, dharma_navigation's with_blocked.
    assert hasattr(Pose2D, 'from_array')
    assert hasattr(SectorPoints, 'with_blocked')


def test_tag_tables_without_a_caller_are_private():
    # The tags file is checked inside io; no package reads the tables themselves.
    for name in ('TAG_FAMILIES', 'TAG_ROLES'):
        assert name not in dio.__all__
        assert not hasattr(dio, name)
    assert 'TAG_ROLE_DOCK' in dio.__all__  # dharma_sim names the dock role with it
