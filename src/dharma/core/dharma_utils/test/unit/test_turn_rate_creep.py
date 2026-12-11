"""Rate-aware creep (robot.limits.turn_creep_fast_*) and the known-free turn into unseen space."""

from __future__ import annotations

from dataclasses import replace
import math

import numpy as np
import pytest

from dharma_utils.robot import Body, Footprint, Limits, RobotProfile
from dharma_utils.safety import (
    MIN_TURN_RATE,
    KnownFreeConfig,
    UnseenSpace,
    backup_for_turn,
    beyond_body,
    body_contains,
    creep_reach,
    known_free_limit,
    rotation_room,
    stopping_yaw_rate,
    turn_creep,
    turn_fits,
    turn_rate,
    turn_room,
    unseen_turn_rate,
)
from dharma_utils.safety.known_free import Twist
from dharma_utils.safety.turn import creep_scale, rate_aware

S10 = Footprint(front=0.42, rear=0.42, half_width=0.23)
GUARDS = Body(
    boxes=(0.44, 0.53, -0.07, 0.07, 0.395, 0.495, -0.53, -0.44, -0.07, 0.07, 0.395, 0.495)
)
GUARDED = RobotProfile(footprint=S10, body=GUARDS).footprint  # reach 0.535 m (the guard tips)
# the S10 robot.yaml of 2026-12-10, with the yaw braking measured that night (2.1 rad/s^2 less
# 25 %): the old model, and the creep against the rate (1.0 rad/s: 0.6 of it at 0.3)
OLD = Limits(
    max_wz=1.0, max_yaw_accel=1.6, reaction_time=0.5, turn_forward_left=0.10,
    turn_forward_right=0.12, turn_lateral_right=0.05, turn_settle_time=0.7, turn_drift=0.12,
    turn_front_clearance=0.12,
)  # fmt: skip
NEW = replace(OLD, turn_creep_fast_rate=1.0, turn_creep_fast_scale=0.6)
BARE = {'turn_drift': 0.0, 'turn_front_clearance': 0.0}  # the creep alone
PIVOT = Limits(max_wz=1.0, max_yaw_accel=1.6, reaction_time=0.5)  # no creep
YAW_MARGIN = 0.15  # rad, the S10 field.yaw_margin
TOLERANCE_M = 0.015  # sampled centres and 1 deg steps: the least it may miss by


def ring(radius: float, n: int = 720) -> np.ndarray:
    """Return obstacles all around at radius (m)."""
    t = np.linspace(-math.pi, math.pi, n, endpoint=False)
    return radius * np.column_stack((np.cos(t), np.sin(t)))


def old_turn_creep(limits, direction, rate):
    """turn_creep() as it was before the rate-aware creep."""
    vx, vy = limits.turn_creep(direction)
    if not (vx > 0.0 or vy != 0.0):
        return None, 0.0
    sign = 1.0 if direction >= 0.0 else -1.0
    w = max(abs(rate), MIN_TURN_RATE)
    lateral = (0.0, 1.0) if vy != 0.0 else (0.0,)
    centres = [
        (-sign * vy * j / w, sign * vx * i / w) for i in (0, 0.25, 0.5, 0.75, 1) for j in lateral
    ]
    return np.array(centres), max(vx, 0.0) * limits.turn_settle_time


def old_turn_rate(footprint, points, direction, limits, margin):
    """turn_rate() as it was: room at MIN_TURN_RATE for every creeping turn."""

    def allowed(rate):
        centres, ahead = old_turn_creep(limits, direction, rate)
        drift, front = limits.turn_drift, limits.turn_front_clearance
        room = rotation_room(footprint, points, direction, drift, front, centres, ahead) - margin
        return stopping_yaw_rate(room, limits.max_yaw_accel, limits.reaction_time)

    rate = abs(direction)
    vx, vy = limits.turn_creep(direction)
    if not (vx > 0.0 or vy != 0.0):
        return min(rate, allowed(rate))
    floor = allowed(MIN_TURN_RATE)
    if floor < MIN_TURN_RATE:
        return 0.0
    if floor >= rate:
        return rate
    for _ in range(4):
        free = allowed(rate)
        if free >= rate:
            return rate
        rate = max(free, floor)
    return rate if allowed(rate) >= rate else floor


@pytest.mark.parametrize(
    'limits',
    [OLD, replace(OLD, max_yaw_accel=0.5), replace(OLD, turn_creep_fast_scale=0.4)],
)
def test_off_by_default_every_number_is_the_old_one(limits):
    assert Limits().turn_creep_fast_rate == 0.0 and Limits().turn_creep_fast_scale == 1.0
    assert not rate_aware(limits)  # the scale alone does nothing
    rng = np.random.RandomState(13)
    for direction in (1.0, -1.0, 0.6, -0.3, 0.2):
        for rate in (0.1, 0.3, 0.6, 1.0, 1.4):
            centres, ahead = turn_creep(limits, direction, rate)
            old, old_ahead = old_turn_creep(limits, direction, rate)
            assert np.array_equal(centres, old) and ahead == old_ahead
        reach, old_reach = creep_reach(limits, direction), old_turn_creep(limits, direction, 0.3)
        assert reach == 2.0 * float(np.hypot(*old_reach[0].T).max()) + old_reach[1]
        for _ in range(25):
            points = rng.uniform(-1.4, 1.4, (rng.randint(1, 4), 2))
            new = turn_rate(GUARDED, points, direction, limits, YAW_MARGIN)
            assert new == old_turn_rate(GUARDED, points, direction, limits, YAW_MARGIN)


def test_the_creep_falls_with_the_rate_and_carries_its_ramp():
    assert [creep_scale(NEW, w) for w in (0.2, 0.3, 0.65, 1.0, 1.5)] == pytest.approx(
        [1.0, 1.0, 0.8, 0.6, 0.6]
    )
    rows, ahead = turn_creep(NEW, -1.0, 1.0)  # right: 0.12 forward, 0.05 to the left
    ramp = 1.0 / 1.6  # s from rest to 1 rad/s, and back
    assert rows.shape == (19, 5)  # 10 centres, each from base_link and from its ramp-up start
    assert turn_creep(NEW, 1.0, 1.0)[0].shape == (9, 5)  # left: 0.10 forward, none sideways
    assert rows[:, 1].min() == pytest.approx(-0.12 * 0.6)  # the circle of 1 rad/s: 7 cm
    assert rows[:, 0].max() == pytest.approx(0.05)
    assert rows[:, 2].max() == pytest.approx(0.12 * (1.0 - 0.3) * ramp)  # the ramp-up, first
    assert rows[:, 3].max() == pytest.approx(0.05 * 0.5 * ramp)
    assert rows[:, 4].max() == pytest.approx(0.05 * 0.5 * ramp)  # aside while braking
    assert ahead == pytest.approx(0.12 * (ramp + 0.6 * 0.7))  # braking, then settling at 0.6
    assert not rows[rows[:, 1] == 0.0, 2].any()  # no creep: no ramp-up creep either
    for row in rows[np.hypot(rows[:, 2], rows[:, 3]) > 0.0]:  # a lagging creep: from base_link
        lagging = np.all(rows[:, [0, 1, 4]] == row[[0, 1, 4]], axis=1) & ~rows[:, 2:4].any(axis=1)
        assert lagging.sum() == 1
    slow, _ = turn_creep(NEW, -1.0, 0.3)  # the slowest: the old centres
    assert np.array_equal(
        np.unique(slow[:, :2], axis=0), np.unique(old_turn_creep(OLD, -1.0, 0.3)[0], axis=0)
    )
    for faster, capped in ((1.4, 1.0), (0.1, 0.3)):  # no faster than max_wz, no slower
        assert np.array_equal(turn_creep(NEW, 1.0, faster)[0], turn_creep(NEW, 1.0, capped)[0])
    assert turn_creep(replace(NEW, turn_forward_left=0.0), 1.0, 1.0) == (None, 0.0)


def test_a_fast_s10_pivot_turns_about_its_own_small_circle():
    bare, old = replace(NEW, **BARE), replace(OLD, **BARE)
    for w in (1.0, -1.0):  # the creep alone (no drift, no front gap)
        assert turn_rate(GUARDED, ring(0.55), w, bare, YAW_MARGIN) == 0.0  # the guard tips
        assert turn_rate(GUARDED, ring(0.70), w, bare, YAW_MARGIN) < 1.0  # ramp, brake, settle
        assert turn_rate(GUARDED, ring(0.78), w, bare, YAW_MARGIN) == 1.0
    # a left pivot at 1.0 rad/s from 0.73 m, where the slowest turn has no room: the old model
    # let both go (no ramp-up nor braking creep), the slow turn's room grew by them
    assert turn_rate(GUARDED, ring(0.73), 1.0, bare, YAW_MARGIN) == 1.0
    assert turn_rate(GUARDED, ring(0.73), 0.3, bare, YAW_MARGIN) == 0.0
    assert turn_rate(GUARDED, ring(0.73), 0.3, old, YAW_MARGIN) == pytest.approx(0.3)
    for w in (1.0, -1.0):  # with the S10 drift (0.12) and front gap (0.12)
        assert turn_rate(GUARDED, ring(0.85), w, NEW, YAW_MARGIN) < 1.0
        assert turn_rate(GUARDED, ring(0.95), w, NEW, YAW_MARGIN) == 1.0


def test_a_slow_turn_still_needs_at_least_the_old_room():
    rng = np.random.RandomState(4)
    wall = np.column_stack((np.full(61, 0.75), np.linspace(-1.5, 1.5, 61)))
    for _ in range(120):
        points = rng.uniform(-1.3, 1.3, (rng.randint(1, 4), 2))
        for direction in (0.3, -0.3, 0.2):
            new = turn_room(GUARDED, points, direction, NEW, MIN_TURN_RATE)
            assert new <= turn_room(GUARDED, points, direction, OLD, MIN_TURN_RATE)
            slow = turn_rate(GUARDED, points, direction, NEW, YAW_MARGIN)
            assert slow <= turn_rate(GUARDED, points, direction, OLD, YAW_MARGIN)
        turn = math.radians(rng.choice([-120.0, -60.0, 45.0, 90.0]))
        if turn_fits(GUARDED, points, turn, NEW):  # planned turns: at the slowest rate
            assert turn_fits(GUARDED, points, turn, OLD)
    for turn in (math.radians(-90.0), math.radians(90.0)):
        back = backup_for_turn(GUARDED, wall, turn, NEW, YAW_MARGIN, top=0.8)
        assert back >= backup_for_turn(GUARDED, wall, turn, OLD, YAW_MARGIN, top=0.8)


def penetration(point, x, y, yaw) -> np.ndarray:
    """Return how deep (m) point is inside the body or a part at each pose (< 0: outside)."""
    c, s = np.cos(yaw), np.sin(yaw)
    dx, dy = point[0] - x, point[1] - y
    qx, qy = c * dx + s * dy, -s * dx + c * dy
    deepest = np.full(np.shape(yaw), -np.inf)
    for centre, box in [(np.zeros(2), GUARDED), *GUARDED.boxes()]:
        rx, ry = qx - centre[0], qy - centre[1]
        depth = np.minimum(np.minimum(box.front - rx, rx + box.rear), box.half_width - np.abs(ry))
        deepest = np.maximum(deepest, depth)
    return deepest


def ramped_turn(limits, w: float, angle: float, k: float, j: float, lag: float, dt=0.004):
    """Return the poses (x, y, yaw) of a ramped, held, braked and settling turn of angle (rad)."""
    # from rest to |w| at max_yaw_accel, held, braked to rest, then settling: the forward creep
    # k of the model's, at the full turn_forward_* while the rate ramps (the slow rates), its
    # rate's while held and after (turn_settle_time); sideways j of turn_lateral_* while it
    # turns; while it ramps up only lag of that (a creep slow to start)
    a, sign, top = limits.max_yaw_accel, math.copysign(1.0, w), abs(w)
    vx, vy = limits.turn_creep(w)
    top = min(top, math.sqrt(a * angle))  # a short turn never gets to w
    t_ramp, t_hold = top / a, (angle - top * top / a) / top
    t_stop = 2.0 * t_ramp + t_hold
    held = creep_scale(limits, top)
    x = y = yaw = 0.0
    poses = [(x, y, yaw)]
    for t in np.arange(0.0, t_stop + limits.turn_settle_time, dt):
        rate = min(a * t, top, max(a * (t_stop - t), 0.0))
        if t >= t_stop:
            fx, fy = k * vx * held, 0.0
        elif t < t_ramp:
            fx, fy = lag * k * vx, lag * j * vy
        elif t < t_ramp + t_hold:
            fx, fy = k * vx * held, j * vy
        else:
            fx, fy = k * vx, j * vy
        x += (math.cos(yaw) * fx - math.sin(yaw) * fy) * dt
        y += (math.sin(yaw) * fx + math.cos(yaw) * fy) * dt
        yaw += sign * rate * dt
        poses.append((x, y, yaw))
    return np.array(poses).T


@pytest.mark.parametrize('yaw_accel', [0.5, 1.6])
def test_a_ramped_turn_creeping_up_to_the_model_never_enters_what_it_allows(yaw_accel):
    limits = replace(NEW, max_yaw_accel=yaw_accel, **BARE)
    rng = np.random.RandomState(11)
    worst, checked = 0.0, 0
    while checked < 150:
        w = rng.choice([-1.0, 1.0]) * rng.uniform(0.3, 1.0)
        k, j = rng.choice([0.0, 1.0, rng.uniform()]), rng.choice([0.0, 1.0, rng.uniform()])
        lag = rng.choice([0.0, 1.0, rng.uniform()])
        point = rng.uniform(-1.2, 1.2, 2)
        if penetration(point, 0.0, 0.0, 0.0) > -0.01:
            continue
        checked += 1
        room = min(math.pi, turn_room(GUARDED, point[None], w, limits, abs(w)))
        if room > 0.0:
            depth = penetration(point, *ramped_turn(limits, w, room, k, j, lag)).max()
            worst = max(worst, float(depth))
    assert worst <= TOLERANCE_M


def test_a_rate_aware_cut_has_room_at_its_own_rate():
    rng = np.random.RandomState(5)
    cut = 0
    for _ in range(250):
        points = rng.uniform(-1.6, 1.6, (2, 2))
        if S10.contains(points, 0.15).any():
            continue
        for w in (-1.0, 0.8):
            rate = turn_rate(GUARDED, points, w, NEW, YAW_MARGIN)
            assert rate == 0.0 or MIN_TURN_RATE <= rate <= abs(w)
            if 0.0 < rate < abs(w):  # the mux, given that rate, lets it go as it is
                cut += 1
                assert turn_rate(GUARDED, points, math.copysign(rate, w), NEW, YAW_MARGIN) == rate
        slow = turn_rate(GUARDED, points, 0.2, NEW, YAW_MARGIN)  # below MIN_TURN_RATE
        assert slow in (0.0, 0.2)
        assert (slow == 0.2) == (turn_rate(GUARDED, points, 0.3, NEW, YAW_MARGIN) == 0.3)
    assert cut > 5


def test_creep_reach_holds_every_rate():
    for direction in (1.0, -1.0):
        reach = creep_reach(NEW, direction)
        slow, _ = turn_creep(NEW, direction, MIN_TURN_RATE)
        centre = float(np.hypot(slow[:, 0], slow[:, 1]).max())  # the widest
        for rate in np.linspace(MIN_TURN_RATE, NEW.max_wz, 15):
            rows, ahead = turn_creep(NEW, direction, rate)
            moved = np.hypot(rows[:, 2], rows[:, 3]) + np.abs(rows[:, 4])
            assert 2.0 * centre + float(moved.max()) + ahead <= reach + 1e-12
        assert reach >= creep_reach(OLD, direction)


def test_the_known_free_turn_checks_the_rate_it_lets_go():
    n = 360
    theta = -math.pi + (np.arange(n) + 0.5) * 2.0 * math.pi / n
    for line in (0.75, 0.9):  # unseen from a line across ahead
        x = line / np.maximum(np.cos(theta), 1e-9)
        ranges = np.where(np.abs(theta) < math.radians(60.0), x, 5.0)
        space = UnseenSpace.of(GUARDED, -math.pi, 2.0 * math.pi / n, ranges, 5.0)
        for drift_rate in (0.0, 0.3):
            config = KnownFreeConfig(enabled=True, turn_drift_rate=drift_rate)
            for w in (1.0, -1.0, 0.6):
                out = known_free_limit(Twist(0.0, 0.0, w), NEW, space, config, 0.5).wz
                assert out == 0.0 or MIN_TURN_RATE - 1e-9 <= abs(out) <= abs(w)
                if out:
                    again = known_free_limit(Twist(0.0, 0.0, out), NEW, space, config, 0.5).wz
                    assert again == pytest.approx(out)


def test_unseen_space_beside_a_part_keeps_the_turn_margin_from_the_part_too():
    theta = -math.pi + (np.arange(360) + 0.5) * math.pi / 180.0
    beside = (theta > math.radians(8.0)) & (theta < math.radians(11.0))  # by the front guard
    space = UnseenSpace.of(GUARDED, -math.pi, math.pi / 180.0, np.where(beside, 0.05, 5.0), 5.0)
    for margin in (0.04, 0.08):
        box_only, kept = space.beyond(margin), beyond_body(space, margin)
        assert body_contains(GUARDED, box_only, margin).any()  # 3 cm beside the guard
        assert not body_contains(GUARDED, kept, margin - 1e-9).any()
        moved = np.hypot(*kept.T) > np.hypot(*box_only.T)
        assert moved.any() and np.array_equal(kept[~moved], box_only[~moved])  # out along the ray
        assert rotation_room(GUARDED, box_only, 1.0) < math.radians(5.0)  # the guard tip swings in
        assert math.isinf(rotation_room(GUARDED, kept, 1.0))  # clear of it
        config = KnownFreeConfig(enabled=True, turn_margin=margin)
        assert known_free_limit(Twist(0.0, 0.0, 1.0), PIVOT, space, config, 0.5).wz == 1.0
    bare = UnseenSpace.of(S10, -math.pi, math.pi / 180.0, np.where(beside, 0.05, 5.0), 5.0)
    assert beyond_body(bare, 0.04) is bare.beyond(0.04)  # no parts: as it was


def test_turn_unseen_cap_lets_a_turn_into_unseen_space_go_at_unseen_speed():
    all_round = np.full(
        360, 0.05
    )  # unseen right from the body (the S10 standing band, at its worst)
    space = UnseenSpace.of(GUARDED, -math.pi, math.pi / 180.0, all_round, 5.0)
    off, on = KnownFreeConfig(enabled=True), KnownFreeConfig(enabled=True, turn_unseen_cap=True)
    assert not off.turn_unseen_cap
    for limits in (PIVOT, NEW, OLD):
        for w in (1.0, -1.0):
            cap = unseen_turn_rate(GUARDED, limits, w, off.unseen_speed)
            vx, vy = limits.turn_creep(w)
            fastest = cap * GUARDED.reach_radius + math.hypot(vx * creep_scale(limits, cap), vy)
            assert fastest == pytest.approx(off.unseen_speed)  # its fastest point at 0.3 m/s
            refused = known_free_limit(Twist(0.0, 0.0, w), limits, space, off, 0.5).wz
            assert abs(refused) < 0.15  # a few degrees of known-free room at most
            out = known_free_limit(Twist(0.0, 0.0, w), limits, space, on, 0.5).wz
            assert out == pytest.approx(math.copysign(cap, w))
            slow = known_free_limit(Twist(0.0, 0.0, w * 0.2), limits, space, on, 0.5).wz
            assert slow == pytest.approx(w * 0.2)  # never above the turn asked for
    assert unseen_turn_rate(GUARDED, PIVOT, 1.0, 0.3) == pytest.approx(0.3 / GUARDED.reach_radius)
    assert 0.38 < unseen_turn_rate(GUARDED, NEW, 1.0, 0.3) < 0.39  # 0.10 m/s forward creep
    assert 0.31 < unseen_turn_rate(GUARDED, NEW, -1.0, 0.3) < 0.33  # 0.12 and 0.05 m/s
    assert unseen_turn_rate(GUARDED, NEW, -1.0, 0.1) == 0.0  # the creep alone is faster
    drifting = replace(NEW, turn_drift=0.12)
    rated = replace(on, turn_drift_rate=0.3)  # turn_drift_rate bounds it
    assert known_free_limit(Twist(0.0, 0.0, 1.0), drifting, space, rated, 0.5).wz == 0.3
    seen = UnseenSpace.of(GUARDED, -math.pi, math.pi / 180.0, np.full(360, 5.0), 5.0)
    assert known_free_limit(Twist(0.0, 0.0, 1.0), NEW, seen, on, 0.5).wz == 1.0
