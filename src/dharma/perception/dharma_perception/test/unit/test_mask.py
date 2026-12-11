"""visibility_mask: beams that never return off the robot close their bin of the head's mask."""

from __future__ import annotations

import json

import numpy as np
from two_heads import FRONT, HEADS, REAR

from dharma_perception import visibility_mask
from dharma_perception.core.mask import build_mask, owner, ring_gaps, small_regions
from dharma_perception.core.visibility import Head, Mask

HEAD_ARGS = [
    ['--head', 'front', '0.224', '0', '0', '0', '-1.5707963', '3.14159265'],
    ['--head', 'rear', '-0.224', '0', '0', '0', '-1.5707963', '0'],
]


def floor(blocked_left: bool) -> np.ndarray:
    """Floor returns 0.3-2.5 m around the robot (base_link), the near left ones missing."""
    xs, ys = np.meshgrid(np.arange(-2.5, 2.5, 0.02), np.arange(-2.5, 2.5, 0.02))
    xy = np.column_stack((xs.ravel(), ys.ravel()))
    keep = np.abs(xy[:, 0]) > 0.3
    if blocked_left:
        keep &= ~((xy[:, 1] > 0.0) & (np.hypot(xy[:, 0], xy[:, 1]) < 1.0) & (xy[:, 0] > 0))
    return np.column_stack((xy[keep], np.full(int(keep.sum()), -0.29)))


def heads():
    return [Head.of_mount(FRONT, HEADS), Head.of_mount(REAR, HEADS)]


def test_points_belong_to_the_head_that_sees_them():
    points = np.array([[1.0, 0.0, -0.2], [-1.0, 0.0, -0.2], [0.0, 1.0, -0.2]])
    assert owner(heads(), points).tolist() == [0, 1, -1]


def test_a_beam_without_returns_closes_its_bin():
    clouds = [floor(blocked_left=True)] * 3
    never = lambda xyz: np.zeros(len(xyz), dtype=bool)  # noqa: E731
    mask, stats = build_mask(clouds, heads(), 0, never)
    assert stats['clouds'] == 3 and 0.0 < stats['downward_closed_percent'] < 100.0
    front = Head.of_mount(FRONT, HEADS, mask)
    left, right = np.array([[0.6, 0.3, -0.29]]), np.array([[0.6, -0.3, -0.29]])
    assert front.in_view(left).tolist() == [False]
    assert front.in_view(right).tolist() == [True]
    assert front.in_view(np.array([[0.6, 0.3, 0.5]])).tolist() == [True]  # upward: the sky


def test_returns_on_the_robot_do_not_open_a_bin():
    clouds = [floor(blocked_left=False)]
    on_robot = lambda xyz: xyz[:, 1] > 0.0  # noqa: E731  (a body part on the left)
    mask, _ = build_mask(clouds, heads(), 0, on_robot)
    front = Head.of_mount(FRONT, HEADS, mask)
    assert front.in_view(np.array([[0.6, 0.3, -0.29], [0.6, -0.3, -0.29]])).tolist() == [
        False,
        True,
    ]


def test_the_command_writes_one_mask_per_head(tmp_path, capsys):
    cloud = floor(blocked_left=True)
    arrays = {f'{k}_{i}': cloud[:, j] for i in range(2) for j, k in enumerate('xyz')}
    np.savez(tmp_path / 'clouds.npz', **arrays)
    argv = ['--npz', str(tmp_path / 'clouds.npz'), *HEAD_ARGS[0], *HEAD_ARGS[1]]
    argv += ['--elevation', '0', '90', '--range-min', '0.2', '--offset', '0', '0', '0.044']
    argv += ['--footprint', '0.42', '0.42', '0.23', '--base-height', '0.29']
    argv += ['--boxes', '0.44', '0.53', '-0.07', '0.07', '0.3', '0.4', '--out', str(tmp_path)]
    assert visibility_mask.main(argv) == 0
    lines = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert [line['head'] for line in lines] == ['front', 'rear']
    mask = Mask.load(str(tmp_path / 'front.npz'))
    assert mask.open.shape == (45, 180) and not mask.open.all()
    assert all('speckle_opened' in line for line in lines)


def test_a_lone_closed_bin_is_noise_and_a_patch_is_a_body_part():
    closed = np.zeros((20, 30), dtype=bool)
    closed[5, 7] = True  # alone
    closed[10:13, 28:30] = closed[10:13, 0] = True  # 9 bins across the azimuth wrap
    speckle = small_regions(closed, 6)
    assert speckle[5, 7] and int(speckle.sum()) == 1


def test_one_empty_bin_in_an_open_field_stays_open():
    clouds = [floor(blocked_left=False)] * 3
    never = lambda xyz: np.zeros(len(xyz), dtype=bool)  # noqa: E731
    holed = [c[~((np.abs(c[:, 0] - 1.2) < 0.03) & (np.abs(c[:, 1]) < 0.03))] for c in clouds]
    mask, stats = build_mask(holed, heads(), 0, never)
    front = Head.of_mount(FRONT, HEADS, mask)
    assert front.in_view(np.array([[1.2, 0.0, -0.29]])).tolist() == [True]
    assert stats['speckle_opened'] >= 1


def test_a_dead_ring_is_a_gap_and_a_body_part_stays_closed():
    step = np.radians(1.0)
    elevation = (np.arange(90) + 0.5) * step
    closed = np.zeros((90, 360), dtype=bool)
    closed[73, :] = True  # a dead channel: 1 deg across every azimuth
    closed[80:82, :] = True  # two: 2 deg
    closed[20:30, 100:140] = True  # a guard: 10 by 40 deg
    closed[0:2, 200:210] = True  # at the edge of the table: not between open bins
    closed[88, 10:30] = True  # near the axis 20 bins of azimuth span 0.7 deg
    gaps = ring_gaps(closed, elevation, step, step, np.radians(2.0))
    assert gaps[73].all() and gaps[80:82].all() and gaps[88, 10:30].all()
    assert not gaps[20:30].any() and not gaps[0:2].any()
    assert not ring_gaps(closed, elevation, step, step, 0.0).any()
    assert not ring_gaps(closed, elevation, step, step, np.radians(1.5))[80:82].any()
