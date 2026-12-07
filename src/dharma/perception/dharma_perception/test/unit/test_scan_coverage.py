"""A 2D scan: the sectors its rays miss are BLOCKED, a plane outside the height band is blind."""

from __future__ import annotations

import math

import numpy as np
import pytest

from dharma_perception.core.config import BlindConfig, FilterConfig, PerceptionConfig
from dharma_perception.core.coverage import Coverage, Rays
from dharma_perception.core.pipeline import Frame, SectorPipeline
from dharma_perception.core.sectors import BLOCKED, SectorLayout
from dharma_utils.math import Pose2D, default_rng, make_transform, quat_from_rpy
from dharma_utils.robot import RobotProfile

ROBOT = RobotProfile(base_height=0.35)
CIRCLE = SectorLayout.circle(72, 0.1, 4.0)  # 5 deg sectors, the first one behind the robot


def angles(degrees: float, step: float = 0.5) -> np.ndarray:
    """The ray azimuths (rad) of a scan over degrees centred ahead, step deg apart."""
    n = round(degrees / step)
    return np.radians(-degrees / 2.0 + step * np.arange(n))


def scan(degrees: float = 360.0, radius: float = 3.0, step: float = 0.5) -> np.ndarray:
    """The points of a round room in the scan plane (z = 0), a box 1 m ahead."""
    a = angles(degrees, step)
    r = np.where(np.abs(a) < 0.05, 1.0, radius)
    return np.column_stack((r * np.cos(a), r * np.sin(a), np.zeros(len(a))))


def planar(z: float = 0.2, tilt=None, rays: Rays | None = None, xyz=None) -> Frame:
    """A level LaserScan frame with its plane z m above base_link."""
    tilt = np.eye(3) if tilt is None else tilt
    xyz = scan() if xyz is None else xyz
    rays = Rays.of_scan(angles(360.0), np.ones(720, dtype=bool)) if rays is None else rays
    mount = make_transform((0.0, 0.0, z))
    return Frame(xyz, mount, 0.0, tilt, Pose2D(), rays=rays, planar=True)


def sector(layout: SectorLayout, ranges: np.ndarray, degrees: float) -> float:
    """Return the range of the sector that holds the azimuth (deg)."""
    rel = (math.radians(degrees) - layout.angle_min) % (2.0 * math.pi)
    return float(ranges[min(int(rel / layout.increment), layout.num_sectors - 1)])


def test_a_scan_without_rays_has_no_rays():
    """An empty ranges[] gives no Rays at all."""
    assert Rays.of_scan(np.empty(0), np.empty(0, dtype=bool)) is None


def test_a_270_deg_scan_leaves_the_sectors_behind_unseen():
    """A 270 deg scanner ahead: the sectors behind are unseen, those it covers are not."""
    unseen = Coverage(Rays.of_scan(angles(270.0), np.ones(540, dtype=bool)), np.eye(4))
    mask = unseen.unseen(CIRCLE)
    assert sector(CIRCLE, mask, 180.0) and sector(CIRCLE, mask, 140.0)
    assert not sector(CIRCLE, mask, 0.0) and not sector(CIRCLE, mask, 120.0)


def test_the_mount_rotation_turns_the_covered_azimuths():
    """A 180 deg scanner mounted facing backwards covers the sectors behind the robot."""
    flipped = make_transform(quat=quat_from_rpy(0.0, 0.0, math.pi))
    coverage = Coverage(Rays.of_scan(angles(180.0), np.ones(360, dtype=bool)), flipped)
    mask = coverage.unseen(CIRCLE)
    assert not sector(CIRCLE, mask, 180.0) and sector(CIRCLE, mask, 0.0)


def test_a_sector_inside_a_gap_is_unseen_a_single_invalid_ray_is_not():
    """Rays -10 .. 10 deg without a range: those sectors unseen; one invalid ray: none."""
    a = angles(360.0)
    seen = np.ones(len(a), dtype=bool)
    seen[340:381] = False
    mask = Coverage(Rays.of_scan(a, seen), np.eye(4)).unseen(CIRCLE)
    assert sector(CIRCLE, mask, 0.0) and not sector(CIRCLE, mask, 90.0)
    seen = np.ones(len(a), dtype=bool)
    seen[[360, 365]] = False  # on the edge of two sectors (0 deg) and inside one
    assert not Coverage(Rays.of_scan(a, seen), np.eye(4)).unseen(CIRCLE).any()


def test_rays_without_finite_azimuths_leave_every_sector_unseen():
    """A NaN azimuth (a bad angle_increment) sees nothing: every sector is unseen, not free."""
    a = angles(360.0)
    a[[0, 400]] = math.nan
    assert Coverage(Rays.of_scan(a, np.ones(len(a), dtype=bool)), np.eye(4)).unseen(CIRCLE).all()
    nan = np.full(720, math.nan)
    rays = Rays.of_scan(nan, np.ones(720, dtype=bool), reach=10.0)
    result = SectorPipeline(PerceptionConfig(), ROBOT).process(planar(rays=rays))
    assert (result.safety == BLOCKED).all() and (result.front == BLOCKED).all()


def test_the_pipeline_blocks_what_the_rays_do_not_cover():
    """A 270 deg scan: the safety sectors behind are BLOCKED, the box ahead is in both scans."""
    xyz = scan(270.0)
    rays = Rays.of_scan(angles(270.0), np.ones(len(xyz), dtype=bool))
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)
    result = pipeline.process(planar(rays=rays, xyz=xyz))
    assert not result.blocked_reason
    assert sector(pipeline.safety, result.safety, 180.0) == BLOCKED
    assert sector(pipeline.safety, result.safety, 0.0) == pytest.approx(1.0)
    assert result.front.min() == pytest.approx(1.0)
    assert (result.front > BLOCKED).all()  # the front scan lies within the 270 deg


def test_a_scan_plane_inside_the_band_sees_the_box():
    """The plane 0.55 m above the floor: the box 1 m ahead is in the safety scan."""
    result = SectorPipeline(PerceptionConfig(), ROBOT).process(planar(0.2))
    assert not result.blocked_reason
    assert result.safety.min() == np.float32(1.0)


def test_a_scan_plane_below_the_band_blocks_and_names_the_parameters():
    """The plane 0.05 m above the floor (below filter.height_min 0.10): every sector BLOCKED."""
    result = SectorPipeline(PerceptionConfig(), ROBOT).process(planar(-0.3))
    assert set(result.safety.tolist()) == {BLOCKED}
    assert 'filter.height_min' in result.blocked_reason
    assert '0.05 m' in result.blocked_reason


def test_a_scan_plane_above_the_band_blocks():
    """filter.height_max below the plane: every sector BLOCKED, not free."""
    config = PerceptionConfig(filter=FilterConfig(height_max=0.5))
    result = SectorPipeline(config, ROBOT).process(planar(0.2))
    assert set(result.safety.tolist()) == {BLOCKED}
    assert 'filter.height_max' in result.blocked_reason


def test_a_scan_plane_tilted_out_of_the_band_blocks():
    """A pitch that tips most of the plane out of the band leaves too few points: BLOCKED."""
    config = PerceptionConfig(blind=BlindConfig(min_points=300))
    assert not SectorPipeline(config, ROBOT).process(planar(0.2)).blocked_reason
    tilt = make_transform(quat=quat_from_rpy(0.0, 0.6, 0.0))[:3, :3]
    result = SectorPipeline(config, ROBOT).process(planar(0.2, tilt))
    assert set(result.safety.tolist()) == {BLOCKED}
    assert 'blind' in result.blocked_reason


def test_an_empty_scan_is_blind_even_with_blind_min_points_0():
    """ranges[] empty (no rays): every sector BLOCKED, whatever blind.min_points says."""
    config = PerceptionConfig(blind=BlindConfig(min_points=0))
    frame = Frame(np.empty((0, 3)), make_transform((0.0, 0.0, 0.2)), 0.0, np.eye(3), Pose2D(),
                  rays=None, planar=True)  # fmt: skip
    result = SectorPipeline(config, ROBOT).process(frame)
    assert set(result.safety.tolist()) == {BLOCKED} and set(result.front.tolist()) == {BLOCKED}
    assert 'blind' in result.blocked_reason


def test_a_scan_that_sees_nothing_in_range_is_free():
    """Every ray +inf (open space): free evidence, so every sector is free, not blind."""
    a = angles(360.0)
    rays = Rays.of_scan(a, np.ones(len(a), dtype=bool), np.zeros(len(a), dtype=bool))
    result = SectorPipeline(PerceptionConfig(), ROBOT).process(
        planar(rays=rays, xyz=np.empty((0, 3)))
    )
    assert not result.blocked_reason
    assert (result.safety == np.float32(4.0)).all() and (result.front == np.float32(8.0)).all()


def test_returns_tipped_onto_the_floor_are_no_evidence():
    """Nose down: the rays ahead hit the floor (out of the band), those behind see nothing."""
    a = angles(360.0)
    ahead = np.abs(a) < math.pi / 2.0
    xyz = np.column_stack((3.0 * np.cos(a[ahead]), 3.0 * np.sin(a[ahead]), np.zeros(ahead.sum())))
    rays = Rays.of_scan(a, np.ones(len(a), dtype=bool), ahead)
    tilt = make_transform(quat=quat_from_rpy(0.0, 0.3, 0.0))[:3, :3]
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)
    result = pipeline.process(planar(tilt=tilt, rays=rays, xyz=xyz))
    assert sector(pipeline.safety, result.safety, 0.0) == BLOCKED
    assert sector(pipeline.safety, result.safety, 30.0) == BLOCKED
    assert sector(pipeline.safety, result.safety, 75.0) == pytest.approx(3.0, abs=0.05)


def test_free_rays_tipped_out_of_the_band_are_no_evidence():
    """Nose up 0.3 rad, every ray +inf: ahead and behind leave the band (BLOCKED), sides free."""
    a = angles(360.0)
    rays = Rays.of_scan(a, np.ones(len(a), dtype=bool), np.zeros(len(a), dtype=bool))
    tilt = make_transform(quat=quat_from_rpy(0.0, -0.3, 0.0))[:3, :3]
    result = SectorPipeline(PerceptionConfig(), ROBOT).process(
        planar(tilt=tilt, rays=rays, xyz=np.empty((0, 3)))
    )
    assert not result.blocked_reason
    layout = CIRCLE
    assert sector(layout, result.safety, 0.0) == BLOCKED
    assert sector(layout, result.safety, 180.0) == BLOCKED
    assert sector(layout, result.safety, 90.0) == np.float32(4.0)


def test_coverage_is_judged_from_the_sensor_not_from_base_link():
    """A 180 deg scanner at the front edge cannot see beside the robot: those sectors BLOCKED."""
    a = angles(180.0)
    xyz = np.column_stack((3.0 * np.cos(a), 3.0 * np.sin(a), np.zeros(len(a))))
    rays = Rays.of_scan(a, np.ones(len(a), dtype=bool))
    mount = make_transform((0.4, 0.0, 0.2))
    frame = Frame(xyz, mount, 0.0, np.eye(3), Pose2D(), rays=rays, planar=True)
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)
    result = pipeline.process(frame)
    assert not result.blocked_reason
    assert sector(pipeline.safety, result.safety, 84.0) == BLOCKED  # (0.05, 0.5): 125 deg there
    assert sector(pipeline.safety, result.safety, -84.0) == BLOCKED
    assert sector(pipeline.safety, result.safety, 0.0) > 2.5
    assert sector(pipeline.safety, result.safety, 30.0) > 2.5


def test_a_laserscan_input_needs_k_1_for_one_ray_obstacles():
    """k 2 loses a leg one ray hits, so laserscan refuses k > 1; with k 1 the leg is kept."""
    from dharma_utils.config import ConfigError, build

    scan = {'input.type': 'laserscan', 'input.pointcloud_topic': 'scan'}
    for key in ('front.k', 'safety.k'):
        one = {'front.k': 1, 'safety.k': 1, key: 2}
        with pytest.raises(ConfigError, match=key.replace('.', r'\.')):
            build(PerceptionConfig, {**scan, **one})
    config = build(PerceptionConfig, {**scan, 'front.k': 1, 'safety.k': 1})
    cloud = {'input.type': 'pointcloud2', 'input.pointcloud_topic': 'points'}
    assert build(PerceptionConfig, cloud).safety.k == 2
    a = angles(360.0)
    r = np.where(np.arange(len(a)) == 360, 1.5, 8.0)  # one ray at 0 deg hits a leg 1.5 m ahead
    xyz = np.column_stack((r * np.cos(a), r * np.sin(a), np.zeros(len(a))))
    pipeline = SectorPipeline(config, ROBOT)
    result = pipeline.process(planar(xyz=xyz, rays=Rays.of_scan(a, np.ones(len(a), dtype=bool))))
    assert sector(pipeline.safety, result.safety, 0.0) == pytest.approx(1.5)


def test_rays_on_the_robot_body_leave_the_sectors_behind_it_blocked():
    """Rays 150 .. 210 deg hit the body 0.1 m away: the sectors behind it are BLOCKED, not free."""
    a = angles(360.0)
    r = np.where(np.abs(a) >= math.radians(150.0), 0.1, 3.0)
    xyz = np.column_stack((r * np.cos(a), r * np.sin(a), np.zeros(len(a))))
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)
    result = pipeline.process(planar(xyz=xyz))
    assert not result.blocked_reason
    assert sector(pipeline.safety, result.safety, 180.0) == BLOCKED
    assert sector(pipeline.safety, result.safety, 160.0) == BLOCKED
    assert sector(pipeline.safety, result.safety, 0.0) == pytest.approx(3.0)
    assert sector(pipeline.safety, result.safety, 140.0) == pytest.approx(3.0)


def test_free_space_reaches_no_farther_than_the_scanner():
    """A scanner with range_max 2 m sees every ray +inf: the sectors are free out to 2 m only."""
    a = angles(360.0)
    rays = Rays.of_scan(a, np.ones(len(a), dtype=bool), np.zeros(len(a), dtype=bool), reach=2.0)
    result = SectorPipeline(PerceptionConfig(), ROBOT).process(
        planar(rays=rays, xyz=np.empty((0, 3)))
    )
    assert not result.blocked_reason
    assert (result.safety == np.float32(2.0)).all() and (result.front == np.float32(2.0)).all()


def test_free_space_reaches_no_farther_than_the_scanner_from_its_mount():
    """A 2 m scanner 0.4 m ahead of base_link: free 1.6 m behind the robot, 2.4 m ahead."""
    a = angles(360.0)
    rays = Rays.of_scan(a, np.ones(len(a), dtype=bool), np.zeros(len(a), dtype=bool), reach=2.0)
    frame = Frame(np.empty((0, 3)), make_transform((0.4, 0.0, 0.2)), 0.0, np.eye(3), Pose2D(),
                  rays=rays, planar=True)  # fmt: skip
    pipeline = SectorPipeline(PerceptionConfig(), ROBOT)
    result = pipeline.process(frame)
    assert not result.blocked_reason
    assert sector(pipeline.safety, result.safety, 180.0) == pytest.approx(1.6, abs=1e-3)
    assert sector(pipeline.safety, result.safety, 0.0) == pytest.approx(2.4, abs=0.01)
    assert sector(pipeline.front, result.front, 0.0) == pytest.approx(2.4, abs=0.01)


def test_a_tilted_scan_plane_reaches_no_farther_than_its_level_part():
    """A 2 m scanner pitched 60 deg reaches 1 m level in its worst direction: 1 m everywhere."""
    a = angles(360.0)
    pitched = make_transform(quat=quat_from_rpy(0.0, math.radians(60.0), 0.0))
    coverage = Coverage(Rays.of_scan(a, np.ones(len(a), dtype=bool), reach=2.0), pitched)
    np.testing.assert_allclose(coverage.reach(CIRCLE), 1.0, atol=1e-6)


@pytest.mark.parametrize('reach', [math.nan, -2.0])
def test_a_scan_without_a_valid_range_max_reaches_nothing(reach):
    """A range_max that is NaN or negative caps free space at 0 m and blinds the scan."""
    a = angles(360.0)
    rays = Rays.of_scan(a, np.ones(len(a), dtype=bool), np.zeros(len(a), dtype=bool), reach=reach)
    coverage = Coverage(rays, make_transform((0.4, 0.0, 0.2)))
    np.testing.assert_array_equal(coverage.reach(CIRCLE), BLOCKED)
    result = SectorPipeline(PerceptionConfig(), ROBOT).process(
        planar(rays=rays, xyz=np.empty((0, 3)))
    )
    assert 'range_max' in result.blocked_reason and not result.safety.any()


def through(rays: Rays, mount: np.ndarray, layout: SectorLayout) -> np.ndarray:
    """Return True for the sectors that a seen ray passes through (out to 6 m, either edge)."""
    a = rays.angles[rays.seen][:, None]
    r = np.linspace(0.01, 6.0, 600)[None, :]
    local = np.stack((r * np.cos(a), r * np.sin(a), np.zeros(np.broadcast(a, r).shape)), -1)
    base = local @ np.asarray(mount)[:3, :3].T + np.asarray(mount)[:3, 3]
    azimuth = np.arctan2(base[..., 1], base[..., 0]).ravel()
    hit = np.zeros(layout.num_sectors, dtype=bool)
    for nudge in (-1e-6, 0.0, 1e-6):  # a ray on an edge lies in both sectors
        rel = np.mod(azimuth + nudge - layout.angle_min, 2.0 * math.pi) / layout.increment
        hit[np.minimum(rel.astype(int), layout.num_sectors - 1)] = True
    return hit


@pytest.mark.parametrize('n', [2, 3, 4, 71])
def test_sparse_rays_leave_every_sector_without_a_ray_unseen(n):
    """n rays over a full turn: a sector no ray direction falls in is unseen, never widened."""
    a = 2.0 * math.pi / n * np.arange(n)
    rays = Rays.of_scan(a, np.ones(n, dtype=bool))
    unseen = Coverage(rays, np.eye(4)).unseen(CIRCLE)
    np.testing.assert_array_equal(unseen, ~through(rays, np.eye(4), CIRCLE))
    assert unseen.sum() >= CIRCLE.num_sectors - 2 * n
    dense = Rays.of_scan(angles(360.0, 5.0), np.ones(72, dtype=bool))  # one ray per sector
    assert not Coverage(dense, np.eye(4)).unseen(CIRCLE).any()


def test_no_sector_is_seen_unless_a_seen_ray_lies_in_it():
    """Random scans and mounts: a sector that no seen ray passes through is always unseen."""
    rng = default_rng(2026)
    for _ in range(300):
        n = int(rng.integers(1, 900))
        step = float(rng.uniform(1e-3, 2.0 * math.pi / max(n - 1, 1))) * rng.choice((-1, 1))
        a = float(rng.uniform(-4.0, 4.0)) + step * np.arange(n)
        seen = rng.uniform(size=n) > float(rng.choice((0.0, 0.5, 0.95)))
        rays = Rays.of_scan(a, seen)
        quat = quat_from_rpy(0.0, 0.0, float(rng.uniform(-math.pi, math.pi)))
        mount = make_transform((*rng.uniform(-0.4, 0.4, 2), 0.2), quat)
        unseen = Coverage(rays, mount).unseen(CIRCLE)
        assert (unseen | through(rays, mount, CIRCLE)).all(), (n, step, mount)
