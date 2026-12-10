"""Static or moving on the odom grid: what stays in place is static, what appears is moving."""

from __future__ import annotations

import math

import numpy as np
import pytest

from dharma_perception.core.config_moving import MovingConfig
from dharma_perception.core.grid import VisibilityGrid
from dharma_perception.core.moving import MotionCells
from dharma_utils.math import Pose2D, default_rng

RULE = MovingConfig(enabled=True)  # static after 1.5 s; appeared (free 2 s before): 3 s; 0.1 m
DT = 0.1  # 10 Hz
STILL = Pose2D()
NOTHING = np.empty((0, 2))


S10_HOLD = {'hold_sec': 1.5, 'clear_sec': 0.4}  # the S10's grid hysteresis (dharma_robots)


def grid(**hold) -> VisibilityGrid:
    g = VisibilityGrid(3.0, 0.05, 10.0, 5.0, (0.15,), **hold)
    g.motion = MotionCells(g.n, 0.05, RULE, g.clear_sec)  # seen free: clear_sec, as Seeing
    return g


def everywhere(xy):
    return np.ones(len(xy), dtype=bool)


def beside_unseen(xy):
    """Two heads facing ahead and behind: the slab beside the body is never seen (the S10)."""
    return np.abs(xy[:, 0]) > 0.3


def box(cx: float, cy: float, edge: float = 0.3) -> np.ndarray:
    """The outline of a square box centred at (cx, cy), a point every centimetre."""
    t = np.arange(0.0, edge, 0.01) - edge / 2.0
    h = np.full_like(t, edge / 2.0)
    sides = [np.column_stack(s) for s in ((t, -h), (t, h), (-h, t), (h, t))]
    return np.vstack(sides) + np.array([cx, cy])


def legs(cx: float, cy: float) -> np.ndarray:
    """A person's two legs at ankle height, 0.2 m apart: rings of 0.05 m radius."""
    a = np.linspace(-math.pi, math.pi, 24, endpoint=False)
    ring = 0.05 * np.column_stack((np.cos(a), np.sin(a)))
    return np.vstack((ring + np.array([cx, cy]), ring + np.array([cx + 0.2, cy])))


class Scene:
    """Clouds at 10 Hz: obstacles fixed in odom, the points the heads see from the robot."""

    def __init__(self, g: VisibilityGrid, sees=everywhere):
        self.g, self.sees, self.t = g, sees, 0.0

    def step(self, odom: np.ndarray, pose: Pose2D = STILL, true: Pose2D | None = None):
        """Record one cloud from pose (odom's estimate; true: where the robot really is)."""
        base = (true or pose).inverse().apply(odom) if len(odom) else NOTHING
        base = base[self.sees(base)]
        self.g.update(pose, self.t, self.sees, base, np.full(len(base), 0.15))
        self.t += DT
        return self.g.static(base, pose)

    def kept_static(self) -> np.ndarray:
        """Return the static flags of the remembered obstacles (not seen now)."""
        return self.g.remembered_static()


@pytest.mark.parametrize('hold', [{}, S10_HOLD])
def test_a_box_that_stays_put_is_static_after_static_after_sec(hold):
    scene = Scene(grid(**hold))
    flags = [scene.step(box(1.0, 0.0)) for _ in range(30)]
    assert not any(f.any() for f in flags[:15])  # 0 - 1.4 s: moving (not known static)
    assert all(f.all() for f in flags[15:])  # from 1.5 s: every point of it static


def drive_past(scene: Scene) -> list[tuple[np.ndarray, np.ndarray]]:
    """Drive at 0.4 m/s from 1.2 m before a box beside the path to 1.2 m past it."""
    out = []
    for i in range(61):  # the grid follows the robot: it shifts twice
        out.append(
            (scene.step(box(0.0, 0.7), Pose2D(-1.2 + 0.04 * i, 0.0, 0.0)), scene.kept_static())
        )
    return out


def test_a_box_is_static_after_static_after_sec_while_the_robot_drives_past_it():
    flags = [seen for seen, _ in drive_past(Scene(grid()))]
    assert not any(f.any() for f in flags[:15])
    assert all(f.all() for f in flags[15:])  # in place in odom for 1.5 s: static


def test_a_box_stays_static_through_the_unseen_slab_beside_the_body():
    """Out of view beside the body it stays static (remembered), and when it comes back."""
    steps = drive_past(Scene(grid(**S10_HOLD), sees=beside_unseen))
    assert all(seen.all() and kept.all() for seen, kept in steps[15:])
    assert sum(len(kept) for _, kept in steps) > 100  # it went through the slab


@pytest.mark.parametrize('hold', [{}, S10_HOLD])
def test_a_person_walking_across_free_space_stays_moving_until_settled(hold):
    scene = Scene(grid(**hold))
    for _ in range(10):
        scene.step(NOTHING)  # free space seen for 1 s
    for i in range(41):  # 0.5 m/s across, 1 m ahead
        assert not scene.step(legs(1.0, -1.0 + 0.05 * i)).any(), i
    stood = [scene.step(legs(1.0, 1.0)) for _ in range(35)]  # stops and stands
    assert not any(f.any() for f in stood[:29])  # still moving 2.9 s after stopping
    assert all(f.all() for f in stood[30:])  # static settle_sec (3 s) after stopping


@pytest.mark.parametrize('hold', [{}, S10_HOLD])
def test_a_static_box_that_moves_is_moving_at_once(hold):
    scene = Scene(grid(**hold))
    assert [scene.step(box(1.0, 0.0)) for _ in range(20)][-1].all()
    assert not scene.step(box(1.0, 0.5)).any()  # pushed 0.5 m aside, onto space seen free
    stood = [scene.step(box(1.0, 0.5)) for _ in range(31)]
    assert not any(f.any() for f in stood[:28]) and stood[30].all()  # it appeared: settle_sec


def test_a_static_box_that_grows_a_new_part_is_moving_in_that_part_only():
    scene = Scene(grid())
    for _ in range(20):
        scene.step(box(1.0, 0.0))
    part = np.array([[1.0, -0.45], [1.01, -0.45]])  # 0.3 m off its edge, where it was free
    flags = scene.step(np.vstack((box(1.0, 0.0), part)))
    assert not flags[-2:].any()  # the new part: moving at once
    far = np.hypot(*(box(1.0, 0.0) - [1.0, -0.45]).T) > 0.25
    assert flags[:-2][far].all()  # the rest of the box, away from it, stays static


@pytest.mark.parametrize('hold', [{}, S10_HOLD])
def test_odometry_jitter_of_3_cm_never_makes_a_static_box_moving(hold):
    rng = default_rng(7)
    for placed in (False, True):  # seen from the start; put down where it was free
        scene = Scene(grid(**hold))
        if placed:
            for _ in range(10):
                scene.step(NOTHING)
        flags = []
        for _ in range(150):  # 15 s, the robot still; odom wanders +-3 cm and +-0.5 deg
            x, y = rng.uniform(-0.03, 0.03, 2)
            noisy = Pose2D(x, y, math.radians(rng.uniform(-0.5, 0.5)))
            flags.append(scene.step(box(1.0, 0.0), noisy, true=STILL))
        settled = 50 if placed else 15  # appeared: within the window, then settle_sec
        assert all(f.all() for f in flags[settled:]), placed


def test_a_cleared_grid_knows_nothing_static():
    g = grid()
    scene = Scene(g)
    for _ in range(20):
        scene.step(box(1.0, 0.0))
    g.clear()  # an odom jump, a replay, a long gap
    flags = [scene.step(box(1.0, 0.0)) for _ in range(16)]
    assert not any(f.any() for f in flags[:15]) and flags[15].all()


def test_points_off_the_grid_are_moving():
    scene = Scene(grid())
    wall = np.column_stack((np.full(20, 2.0), np.linspace(-0.5, 0.5, 20)))  # beyond 1.5 m
    flags = [scene.step(np.vstack((box(1.0, 0.0), wall))) for _ in range(30)]
    assert flags[-1][: len(box(1.0, 0.0))].all() and not flags[-1][-20:].any()


def test_a_box_missing_every_other_cloud_settles_with_the_grid_hysteresis():
    """A dark box: hold_sec keeps it, clear_sec (seen free that long: free) keeps it static."""
    scene = Scene(grid(**S10_HOLD))
    flags = [scene.step(NOTHING if k % 2 else box(1.0, 0.0)) for k in range(60)]
    assert not flags[14].any() and all(f.all() for f in flags[16::2])  # 1.5 s, misses counted
    scene.step(NOTHING)  # missed: held by the grid, static all the same
    assert len(scene.kept_static()) > 0 and scene.kept_static().all()


def test_without_clear_sec_one_missed_cloud_is_free_space():
    scene = Scene(grid(hold_sec=1.5))
    flags = [scene.step(box(1.0, 0.0) if k % 2 else NOTHING) for k in range(60)]
    assert not any(f.any() for f in flags)  # it keeps appearing where it was just seen gone


def test_a_person_pacing_over_the_same_spot_stays_moving():
    """Held by the grid (hold_sec) the spot is never cleared: what was seen free still counts."""
    scene = Scene(grid(**S10_HOLD))
    for _ in range(10):
        scene.step(NOTHING)
    for k in range(100):  # 10 s back and forth over 0.6 m at 0.5 m/s, 1 m ahead
        y = 0.05 * abs((k + 6) % 24 - 12) - 0.3
        assert not scene.step(legs(1.0, y)).any(), k


def test_a_person_the_robot_drives_up_to_does_not_settle_out_of_view():
    scene = Scene(grid(), sees=beside_unseen)
    for _ in range(10):
        scene.step(NOTHING)
    for i in range(16):  # walks in, 0.5 m/s, and stops 0.6 m ahead
        scene.step(legs(1.35 - 0.05 * i, 0.5))
    for i in range(1, 11):  # the robot drives on 0.6 m: the person is beside it, unseen
        scene.step(legs(0.6, 0.5), Pose2D(0.06 * i, 0.0, 0.0))
    for _ in range(50):  # 5 s standing there unseen: remembered, never static
        scene.step(legs(0.6, 0.5), Pose2D(0.6, 0.0, 0.0))
        assert len(scene.kept_static()) > 0 and not scene.kept_static().any()
