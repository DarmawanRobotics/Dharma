"""core.preview: the thinned copy of a cloud, spread evenly over its points."""

from __future__ import annotations

import numpy as np
import pytest

from dharma_perception.core.preview import spread, thin


@pytest.mark.parametrize(('count', 'keep'), [(0, 5), (3, 5), (5, 5), (100, 7), (97_000, 4000)])
def test_spread_keeps_first_and_last_evenly(count, keep):
    index = spread(count, keep)
    assert len(index) == min(count, keep)
    assert np.all(np.diff(index) > 0) and (count == 0 or index[0] == 0)
    if count:
        assert index[-1] == count - 1
    if count > keep:
        step = (count - 1) / (keep - 1)
        assert np.diff(index).max() <= np.ceil(step) and np.diff(index).min() >= np.floor(step)


def test_spread_of_nothing_or_one():
    assert spread(10, 0).tolist() == [] and spread(10, 1).tolist() == [0]


def test_thin_returns_float32_points_of_the_cloud():
    xyz = np.arange(30, dtype=np.float64).reshape(10, 3)
    out = thin(xyz, 4)
    assert out.dtype == np.float32 and out.shape == (4, 3)
    assert out.tolist() == xyz[[0, 3, 6, 9]].tolist()
    assert thin(xyz, 0).shape == (0, 3) and thin(np.empty((0, 3)), 5).shape == (0, 3)
