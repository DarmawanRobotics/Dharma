"""field.pivot_hold: the law that keeps a creeping body where its turn in place began."""

from __future__ import annotations

from collections import deque
from dataclasses import replace
import math

import numpy as np
import pytest

from dharma_control.core.command import ZERO, Command
from dharma_control.core.hold import HoldConfig, HoldState, OdomPose, PivotHold
from dharma_utils.robot import Limits

# the Lynx S10 Pro's robot model (dharma_robots s10/robot.yaml): creep while turning in place
S10 = Limits(
    max_vx=1.5,
    max_vy=0.4,
    max_wz=1.0,
    max_accel=1.0,
    max_decel=0.5,
    max_yaw_accel=1.6,
    reaction_time=0.5,
    turn_forward_left=0.10,
    turn_forward_right=0.12,
    turn_lateral_right=0.05,
    turn_settle_time=0.7,
)
ON = HoldConfig(enabled=True)
# the S10 measured 2026-12-10/11: body-frame forward speed of a turn in place at each yaw rate;
# right turns also drift left 0.03-0.06 m/s
RATES = (0.3, 0.42, 0.56, 0.84, 1.0)
FORWARD = (0.095, 0.087, 0.086, 0.069, 0.06)
LEFT_DRIFT = 0.045
DT = 0.01  # s, robot simulation step
COMMAND_PERIOD = 0.05  # 20 Hz, as the app and the follower send
POSE_PERIOD = 0.1  # FAST-LIO at 10 Hz
TURN = Command(0.0, 0.0, 0.6)


def creep(w: float) -> tuple:
    """Return the simulated S10's (forward, left) creep at yaw rate w, grown with it from rest."""
    grown = min(1.0, abs(w) / RATES[0])
    left = LEFT_DRIFT * grown if w < 0.0 else 0.0
    return float(np.interp(abs(w), RATES, FORWARD)) * grown, left


def simulate(
    rate, angle_deg, config=ON, latency=0.2, delay=0.1, lag=0.15, yaw_accel=2.0, kick=0.0
):
    """Turn a simulated S10 in place by angle_deg; return its distances (m) from the start."""
    # the robot follows a command delay s late, its translation with a lag s first-order lag and
    # its yaw rate at yaw_accel; the pose is sampled at 10 Hz and arrives latency s late. kick:
    # a push (m/s, world x) half way through, for 0.5 s
    hold, log = PivotHold(S10), []
    x = y = heading = w = vx = vy = 0.0
    queue, applied, cmd, t, next_command = deque(), ZERO, ZERO, 0.0, 0.0
    duration = math.radians(angle_deg) / abs(rate) + abs(rate) / yaw_accel
    distances = []
    while t < duration:
        log.append((x, y, heading))
        if t >= next_command - 1e-9:
            next_command += COMMAND_PERIOD
            sampled = math.floor((t - latency) / POSE_PERIOD + 1e-9) * POSE_PERIOD
            pose = None
            if sampled >= 0.0:
                px, py, pyaw = log[min(round(sampled / DT), len(log) - 1)]
                pose = OdomPose(px, py, pyaw, sampled)
            cmd = hold.apply(Command(0.0, 0.0, rate), config, True, pose, t)
            queue.append((t + delay, cmd))
        while queue and queue[0][0] <= t + 1e-9:
            applied = queue.popleft()[1]
        w += max(-yaw_accel * DT, min(yaw_accel * DT, applied.wz - w))
        vx += (applied.vx - vx) * DT / lag
        vy += (applied.vy - vy) * DT / lag
        forward, left = creep(w)
        c, s = math.cos(heading), math.sin(heading)
        pushed = kick if abs(t - 0.5 * duration) < 0.25 else 0.0
        x += (c * (vx + forward) - s * (vy + left) + pushed) * DT
        y += (s * (vx + forward) + c * (vy + left)) * DT
        heading += w * DT
        t += DT
        distances.append(math.hypot(x, y))
    return np.array(distances)


@pytest.mark.parametrize('rate', [0.6, -0.6, 1.0, -1.0])
@pytest.mark.parametrize('angle', [90, 360])
def test_with_the_hold_the_body_stays_within_a_few_cm(rate, angle):
    held = simulate(rate, angle)  # the defaults: the feedback takes the creep they leave
    assert held.max() < 0.05
    plain = simulate(rate, angle, HoldConfig())
    assert plain.max() > (0.15 if abs(rate) < 0.8 else 0.08)  # a quarter of a creep circle on


def test_the_s10_values_hold_slow_turns_too():
    s10 = replace(ON, feedforward=0.7)
    for rate in (0.3, -0.3, 0.6, -0.6, 1.0, -1.0):
        assert simulate(rate, 360, s10).max() < 0.035
    assert simulate(0.3, 360, HoldConfig()).max() > 0.5  # the 0.3 rad/s circle walked


@pytest.mark.parametrize(('latency', 'max_age'), [(0.2, 0.3), (0.4, 0.5)])
def test_a_push_is_taken_back_without_ringing(latency, max_age):
    """Poses up to max_age old (10 Hz, latency late), the robot 0.1 s behind its commands."""
    config = replace(ON, max_age_sec=max_age, feedforward=0.7)
    for rate in (0.6, -1.0):
        d = simulate(rate, 2160, config, latency=latency, kick=0.2)
        n = len(d)
        steady, after = d[n // 4 : n // 3], d[-n // 6 :]
        assert d[n // 2 :].max() > steady.max() + 0.04  # the push moved it
        assert after.max() < steady.max() + 0.005  # back where it held before
        assert after.max() - after.min() < 0.005  # no ringing


def test_stale_poses_give_the_plain_turn_in_the_simulation_too():
    walked = simulate(0.6, 90, latency=0.35)  # every pose older than max_age_sec 0.3
    assert walked.max() > 0.15


def pose(x=0.0, y=0.0, yaw=0.0, stamp=0.0) -> OdomPose:
    return OdomPose(x, y, yaw, stamp)


def started(config=ON, t=0.0) -> PivotHold:
    """Return a hold anchored at the origin by a turn's first command at t."""
    hold = PivotHold(S10)
    hold.apply(TURN, config, True, pose(stamp=t), t)
    assert hold.state is HoldState.HOLD
    return hold


FEEDBACK = replace(ON, feedforward=0.0)


def test_the_correction_points_back_to_the_anchor_in_the_base_frame():
    hold = started(FEEDBACK)
    out = hold.apply(TURN, FEEDBACK, True, pose(0.05, 0.0, 0.0, 1.0), 1.0)
    assert out == Command(pytest.approx(-0.05), pytest.approx(0.0), 0.6)
    turned = hold.apply(TURN, FEEDBACK, True, pose(0.05, 0.0, math.pi / 2, 1.1), 1.1)
    assert turned.vx == pytest.approx(0.0, abs=1e-12) and turned.vy == pytest.approx(0.05)
    late = hold.apply(TURN, FEEDBACK, True, pose(0.05, 0.0, 0.0, 1.0), 1.0 + 0.25)
    heading = 0.6 * 0.25  # the body turned on over the pose's age
    assert late.vx == pytest.approx(-0.05 * math.cos(heading))
    assert late.vy == pytest.approx(0.05 * math.sin(heading))


def test_the_feedforward_grows_in_with_the_yaw_rate_and_follows_the_turn():
    hold = PivotHold(S10)
    first = hold.apply(TURN, ON, True, pose(stamp=-0.05), 0.0)  # a pose from before the turn
    assert first == TURN and hold.state is HoldState.WAIT  # grows from 0
    ramp = 0.6 / S10.max_yaw_accel
    half = hold.apply(TURN, ON, True, pose(stamp=-0.05), 0.5 * ramp)
    assert half == Command(pytest.approx(-0.5 * 0.5 * 0.10), 0.0, 0.6)  # feedforward 0.5
    assert hold.state is HoldState.WAIT  # no anchor until a pose of the turn
    right, turn = PivotHold(S10), Command(0.0, 0.0, -0.6)
    right.apply(turn, ON, True, pose(stamp=0.0), 0.0)
    out = right.apply(turn, ON, True, pose(stamp=1.0), 1.0)  # in place: the feedforward alone
    assert out == Command(pytest.approx(-0.5 * 0.12), pytest.approx(-0.5 * 0.05), -0.6)
    fast = replace(S10, turn_creep_fast_rate=1.0, turn_creep_fast_scale=0.6)
    assert PivotHold(fast).creep(1.0, 5.0) == (pytest.approx(0.06), 0.0)  # rate-aware model


def test_the_anchor_is_the_first_pose_of_the_turn():
    hold = PivotHold(S10)
    hold.apply(TURN, FEEDBACK, True, pose(-0.04, stamp=0.9), 1.0)  # before the turn: waits
    assert hold.state is HoldState.WAIT
    hold.apply(TURN, FEEDBACK, True, pose(0.01, stamp=1.0), 1.2)  # stamped at its start
    out = hold.apply(TURN, FEEDBACK, True, pose(0.03, stamp=1.3), 1.3)
    assert out.vx == pytest.approx(-0.02)


@pytest.mark.parametrize(
    'displaced',
    [(0.25, 0.0), (0.0, -0.29), (0.2, 0.2), (-0.2, 0.1), (0.001, 0.0)],
)
def test_the_correction_never_exceeds_max_speed(displaced):
    for config in (ON, replace(ON, gain=5.0, feedforward=1.0), replace(ON, max_speed=0.03)):
        hold = started(config)
        for t in np.arange(0.05, 3.0, 0.05):
            for wz in (0.6, -1.0, 0.06):
                p = pose(*displaced, yaw=float(t), stamp=float(t))
                out = hold.apply(Command(0.0, 0.0, wz), config, True, p, float(t))
                assert out.speed <= config.max_speed + 1e-12 and out.wz == wz


def test_a_missing_old_or_future_pose_gives_the_plain_turn():
    hold = started()
    for p, now in ((None, 1.0), (pose(0.1, stamp=0.6), 1.0), (pose(0.1, stamp=1.5), 1.0)):
        assert hold.apply(TURN, ON, True, p, now) == TURN and hold.state is HoldState.STALE
    out = hold.apply(TURN, FEEDBACK, True, pose(0.1, stamp=1.0), 1.0)  # fresh again: held on
    assert out.vx == pytest.approx(-0.1) and hold.state is HoldState.HOLD
    never = PivotHold(S10)
    assert never.apply(TURN, ON, True, None, 0.0) == TURN and never.state is HoldState.STALE
    for broken in (pose(math.nan, stamp=1.0), pose(yaw=math.inf, stamp=1.0), pose(stamp=math.nan)):
        assert hold.apply(TURN, ON, True, broken, 1.0) == TURN and hold.state is HoldState.STALE


def test_beyond_max_offset_it_gives_up_until_the_turn_ends():
    hold = started()
    assert hold.apply(TURN, ON, True, pose(0.31, stamp=1.0), 1.0) == TURN
    assert hold.state is HoldState.GAVE_UP and hold.offset == pytest.approx(0.31)
    assert hold.apply(TURN, ON, True, pose(0.0, stamp=1.1), 1.1) == TURN  # still given up
    assert hold.apply(ZERO, ON, True, pose(stamp=1.2), 1.2) == ZERO
    hold.apply(TURN, FEEDBACK, True, pose(0.31, stamp=1.3), 1.3)
    assert hold.state is HoldState.HOLD  # a new turn, anchored where it begins


@pytest.mark.parametrize(
    'end',
    [
        Command(0.1, 0.0, 0.6),  # a translation: the operator steers
        Command(0.0, -0.03, 0.6),
        ZERO,  # a stick let go, a re-arming or held source
        Command(0.0, 0.0, 0.05),  # within the deadband
    ],
)
def test_any_other_command_ends_the_turn_and_passes_as_sent(end):
    hold = started(FEEDBACK)
    assert hold.apply(end, FEEDBACK, True, pose(0.05, stamp=1.0), 1.0) == end
    assert hold.state is HoldState.IDLE
    out = hold.apply(TURN, FEEDBACK, True, pose(0.05, stamp=1.1), 1.1)  # anchors anew here
    assert out.vx == pytest.approx(0.0)


def test_a_mode_change_a_reset_and_switching_it_off_end_the_turn():
    hold = started(FEEDBACK)
    out = hold.apply(TURN, FEEDBACK, False, pose(0.05, stamp=1.0), 1.0)  # AUTO now
    assert out.vx == pytest.approx(0.0)  # anchored anew
    hold.reset()  # the mux's own zero: watchdog, e-stop, mode switch
    assert hold.apply(TURN, FEEDBACK, False, pose(0.08, stamp=1.1), 1.1).vx == pytest.approx(0.0)
    assert hold.apply(TURN, HoldConfig(), False, pose(0.2, stamp=1.2), 1.2) == TURN
    assert hold.state is HoldState.OFF
    assert hold.apply(TURN, FEEDBACK, False, pose(0.2, stamp=1.3), 1.3).vx == pytest.approx(0.0)


def test_a_small_translation_of_the_turn_is_replaced_and_its_turn_kept():
    hold = started(FEEDBACK)
    stick = Command(0.02, -0.02, -0.6)  # a stick not quite centred: still a turn in place
    out = hold.apply(stick, FEEDBACK, True, pose(stamp=0.05), 0.05)
    assert out == Command(0.0, 0.0, -0.6)


def test_off_by_default():
    assert not HoldConfig().enabled
    hold = PivotHold(S10)
    assert hold.apply(TURN, HoldConfig(), True, pose(0.1, stamp=1.0), 1.0) is TURN
