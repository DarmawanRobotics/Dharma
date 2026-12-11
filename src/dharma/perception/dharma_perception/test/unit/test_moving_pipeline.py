"""perception/safety_moving from the pipeline: off by default, never nearer than safety_scan."""

from __future__ import annotations

from dataclasses import replace
import math
import time

import numpy as np
import pytest
from test_one_cloud import dense_cloud
from test_unseen_pipeline import frame, sector
from two_heads import FRONT, REAR, ROBOT, config, room

from dharma_perception.core.config import MovingConfig, PerceptionConfig
from dharma_perception.core.moving import moving_ranges
from dharma_perception.core.pipeline import SectorPipeline
from dharma_perception.core.sectors import BLOCKED, kth_ranges_located
from dharma_utils.math import Pose2D

STILL = Pose2D()
WALL = 3.0  # the room's radius: beyond the 3 m grid's reach, so never known static


def ready(**moving) -> SectorPipeline:
    on = replace(config(heights=(0.15,)), moving=MovingConfig(enabled=True, **moving))
    pipeline = SectorPipeline(on, ROBOT)
    pipeline.seeing.set_heads([FRONT, REAR], [None, None])
    return pipeline


def post(x: float, y: float) -> np.ndarray:
    """A 6 cm post at (x, y) in base_link, 0.19 m above the floor."""
    a = np.linspace(-math.pi, math.pi, 16, endpoint=False)
    return np.column_stack((x + 0.03 * np.cos(a), y + 0.03 * np.sin(a), np.full(16, -0.1)))


def run(pipeline: SectorPipeline, scene, seconds: float, odom=STILL, start: float = 0.0):
    """Process scene(t) at 10 Hz for seconds; return the results."""
    steps = round(seconds / 0.1)
    return [
        pipeline.process(frame(np.vstack((room(), scene(t))), odom, t))
        for t in start + 0.1 * np.arange(steps)
    ]


def test_moving_is_off_by_default_and_gives_no_ranges():
    assert not PerceptionConfig().moving.enabled
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)
    assert pipeline.process(frame(room(), Pose2D(), 0.0)).moving is None
    assert pipeline.blocked('blind').moving is None
    assert ready().process(frame(room(), Pose2D(), 0.0)).moving is not None


def test_moving_needs_the_visibility_grid_and_settles_no_sooner_than_static():
    lone = replace(PerceptionConfig(), moving=MovingConfig(enabled=True))
    assert 'moving.enabled needs visibility.enabled (the odom grid)' in lone.validate()
    hasty = replace(config(), moving=MovingConfig(enabled=True, settle_sec=1.0))
    assert hasty.validate() == ['moving.settle_sec must not be below static_after_sec']
    assert replace(config(), moving=MovingConfig(enabled=True)).validate() == []


def test_a_post_that_stays_put_leaves_the_moving_scan_after_static_after_sec():
    pipeline = ready()
    results = run(pipeline, lambda t: post(0.8, 0.3), 2.5)
    at = sector(math.degrees(math.atan2(0.3, 0.8)))
    for result in results:
        assert result.safety[at] == pytest.approx(0.82, abs=0.02)  # always in the safety scan
        assert np.all(result.moving >= result.safety)
        others = np.abs(result.moving - result.safety) > 0.0
        assert set(np.flatnonzero(others)) <= {at - 1, at, at + 1}  # the post's sectors only
    assert all(r.moving[at] == r.safety[at] for r in results[:15])  # not yet known static
    assert all(r.moving[at] == pytest.approx(WALL, abs=0.02) for r in results[15:])  # the wall


def test_a_person_walking_past_stays_in_the_moving_scan_at_their_range():
    pipeline = ready()
    run(pipeline, lambda t: np.empty((0, 3)), 1.0)  # free space seen

    def walking(t):  # 0.5 m/s from right to left, 1 m ahead
        return post(1.0, -1.0 + 0.5 * (t - 1.0))

    for result in run(pipeline, walking, 3.0, start=1.0):
        assert np.array_equal(result.moving, result.safety)


def test_blocked_sectors_stay_blocked():
    pipeline = ready()
    assert set(pipeline.blocked('LiDAR blind').moving.tolist()) == {BLOCKED}
    blind = pipeline.process(frame(post(0.8, 0.3), Pose2D(), 0.0))  # 16 points: blind
    assert blind.blocked_reason and set(blind.moving.tolist()) == {BLOCKED}
    safety = np.array([BLOCKED, np.nan, -1.0, 0.5, 4.0, 1.0], dtype=np.float32)
    moving = np.array([4.0, 4.0, 4.0, 4.0, 4.0, 0.2], dtype=np.float32)
    out = moving_ranges(safety, moving)
    assert out[0] == BLOCKED and np.isnan(out[1]) and out[2] == -1.0  # copied as they were
    assert out[3:].tolist() == [4.0, 4.0, 1.0]  # never nearer than the safety scan
    assert out.dtype == np.float32


def test_without_an_odom_pose_nothing_is_static():
    pipeline = ready()
    for result in run(pipeline, lambda t: post(0.8, 0.3), 2.5, odom=None):
        assert np.array_equal(result.moving, result.safety)


def dense_run(k: int = 2, passes: int = 5) -> SectorPipeline:
    """A pipeline after S10-sized clouds (98k points) seen again and again: much is static."""
    pipeline = ready()
    pipeline = SectorPipeline(
        replace(pipeline.config, safety=replace(pipeline.config.safety, k=k)), ROBOT
    )
    pipeline.seeing.set_heads([FRONT, REAR], [None, None])
    clouds = [dense_cloud(i) for i in range(4)]
    for n in range(passes * len(clouds)):
        pipeline.process(frame(clouds[n % len(clouds)], STILL, 0.1 * n))
    return pipeline


@pytest.mark.parametrize('k', [1, 2, 3])
def test_the_moving_ranges_are_the_kth_nearest_of_the_points_not_static(k):
    """Only the sectors with a static point are binned again: as if every point were."""
    pipeline = dense_run(k)
    obstacles = pipeline.filter(frame(dense_cloud(9), STILL, 10.0)).obstacles
    live, _, located = pipeline._safety(obstacles)
    rows, idx, r = located
    static = pipeline.seeing.static(obstacles.xy[rows])
    assert 1000 < static.sum() < len(rows) - 1000
    plain = kth_ranges_located(pipeline.safety, idx[~static], r[~static], k)
    assert np.array_equal(pipeline._moving(obstacles, located, live, np.empty((0, 2))), plain)


def test_the_moving_scan_costs_little_per_cloud(monkeypatch, capsys):
    """Time per S10-sized cloud (98k points) of the classification, against the whole cloud."""
    pipeline = dense_run()
    spent = {'moving': 0.0, 'process': 0.0}

    def timed(name, f):
        def wrapper(*args, **kwargs):
            start = time.perf_counter()
            out = f(*args, **kwargs)
            spent[name] += time.perf_counter() - start
            return out

        return wrapper

    monkeypatch.setattr(pipeline, '_moving', timed('moving', pipeline._moving))
    grid = pipeline.seeing.grid
    monkeypatch.setattr(grid.motion, 'update', timed('moving', grid.motion.update))
    clouds = [dense_cloud(i) for i in range(4)]
    n = 24
    for i in range(n):
        timed('process', pipeline.process)(frame(clouds[i % 4], STILL, 10.0 + 0.1 * i))
    moving, process = (spent[name] / n * 1000.0 for name in ('moving', 'process'))
    with capsys.disabled():
        print(f'\nper cloud: {process:.1f} ms, of which static or moving {moving:.2f} ms')
    assert moving < 0.25 * process  # a fraction of the cloud's own time
