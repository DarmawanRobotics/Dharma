"""Keeping the pose over a short odometry restart: gaps, samples and the judgement (no ROS)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from dharma_localization.core.carry import (
    AMBIGUOUS,
    MOVING_WORDS,
    NO_GAP,
    Carry,
    CarryOver,
    Gap,
    Sample,
    judge,
)
from dharma_localization.core.config import DockConfig
from dharma_utils.math import Pose2D

CFG = DockConfig(enabled=True)  # gap 30 s, 0.3 m/s, 15 deg/s, sigmas 0.1 m and 3 deg
BASE = Pose2D(4.0, 2.0, 1.0)  # map->base before the restart
ODOM = Pose2D(1.0, 0.5, 0.2)  # odom->base before the restart
COV = np.diag([0.02**2, 0.03**2, math.radians(1.0) ** 2])
DT = 0.05


def fresh(carry, t0: float, t1: float, odom=ODOM, base=BASE, step=None, word=None):
    """Feed fresh ticks every DT from t0 up to t1 (odom moving by step); return the results."""
    out, t = [], t0
    while t < t1 - 1e-9:
        cov = None if base is None else COV
        out.append(carry.feed(t, odom, base, cov, CFG, word=word))
        odom, t = odom if step is None else odom @ step, t + DT
    return out


def stale(carry, t0: float, t1: float) -> list:
    out, t = [], t0
    while t < t1 - 1e-9:
        out.append(carry.feed(t, None, None, None, CFG))
        t += DT
    return out


def restarted(carry, base=BASE, silent=1.0) -> Carry:
    """One second of odometry, a silence, the new odometry at the identity, then the restart."""
    fresh(carry, 0.0, 1.0, base=base)
    stale(carry, 1.0, 1.0 + silent)
    fresh(carry, 1.0 + silent, 1.2 + silent, odom=Pose2D(), base=Pose2D(9.0, 9.0, 0.0))
    return carry.on_restart(1.3 + silent, CFG)


def test_a_still_robot_keeps_its_pose_with_a_grown_uncertainty():
    carry = restarted(CarryOver())
    assert carry.carried and carry.gap.sec == pytest.approx(1.05)
    assert carry.gap.after == Pose2D() and carry.gap.before.odom_base == ODOM
    m = carry.measurement(2.5, CFG)
    assert m.z == BASE and m.source == 'carried_over' and m.stamp == 2.5
    grown = COV + np.diag([0.1**2, 0.1**2, math.radians(3.0) ** 2])
    assert np.allclose(m.covariance, grown)
    message = carry.message()
    assert message.startswith('pose carried over an odometry restart (gap 1.')
    assert message.endswith(' s): dock to re-anchor')


def test_the_reasons_not_to_carry():
    def gap(sec=1.0, base=BASE, cov=COV, speed=0.0, turn=0.0) -> Gap:
        return Gap(Sample(10.0, ODOM, base, cov, speed, turn), 10.0 + sec, Pose2D())

    assert judge(gap(base=None, cov=None), CFG).refusal == 'not localized before the restart'
    assert judge(gap(45.0), CFG).refusal == (
        'odometry gap 45.0 s is longer than dock.carry_max_gap_sec (30 s)')  # fmt: skip
    assert judge(gap(speed=0.62), CFG).refusal == 'moving 0.62 m/s at the restart'
    assert judge(gap(turn=40.0), CFG).refusal == 'turning 40 deg/s at the restart'
    assert judge(gap(30.0, speed=0.3, turn=15.0), CFG).carried  # the limits are allowed
    off = DockConfig(carry_max_gap_sec=0.0)
    assert 'longer than dock.carry_max_gap_sec (0 s)' in judge(gap(0.6), off).refusal
    refused = judge(gap(base=None, cov=None), CFG)
    why = 'not carried over: not localized before the restart'
    assert refused.message() == f'odometry restarted: localize again ({why})'
    assert not restarted(CarryOver(), base=None).carried
    alone = CarryOver()
    fresh(alone, 0.0, 2.0)
    assert alone.on_restart(2.0, CFG).refusal == 'no odometry gap before the restart'


def test_speed_and_turn_rate_over_the_last_half_second():
    carry = CarryOver()
    fresh(carry, 0.0, 1.0, step=Pose2D(0.05, 0.0, math.radians(1.0)))  # 1 m/s, 20 deg/s
    assert carry.last.speed == pytest.approx(1.0, rel=1e-2)  # a chord of the arc
    assert carry.last.turn == pytest.approx(20.0, rel=1e-6)
    stale(carry, 1.0, 2.0)
    fresh(carry, 2.0, 2.2, odom=Pose2D())
    assert carry.last.speed == 0.0  # nothing measured across the silence
    assert carry.on_restart(2.2, CFG).refusal == 'moving 1.00 m/s at the restart'


def test_the_sample_before_the_gap_is_kept_as_it_was():
    carry = CarryOver()
    fresh(carry, 0.0, 1.0)
    stale(carry, 1.0, 2.0)
    fresh(carry, 2.0, 3.0, odom=Pose2D(), base=Pose2D(-7.0, 3.0, 2.0))  # old map->odom, new odom
    result = carry.on_restart(3.0, CFG)
    assert result.carried and result.gap.before.base == BASE
    assert result.gap.before.t == pytest.approx(0.95)


def test_short_silences_around_the_real_gap_are_jitter():
    carry, before = CarryOver(), Pose2D(4.5, 2.0, 1.0)
    fresh(carry, 0.0, 1.0)
    stale(carry, 1.0, 1.2)  # 0.25 s from the last fresh tick: too short to count
    fresh(carry, 1.2, 2.0, base=before)
    stale(carry, 2.0, 3.5)
    fresh(carry, 3.5, 3.7, odom=Pose2D(), base=None)
    stale(carry, 3.7, 3.9)
    fresh(carry, 3.9, 4.0, odom=Pose2D(), base=None)
    result = carry.on_restart(4.0, CFG)
    assert result.carried and result.gap.before.base == before
    assert result.gap.sec == pytest.approx(1.55) and result.gap.after == Pose2D()


def test_a_restart_in_the_silence_waits_for_the_odometry():
    carry = CarryOver()
    fresh(carry, 0.0, 1.0)
    stale(carry, 1.0, 1.5)
    waiting = carry.on_restart(1.5, CFG)
    assert waiting.wait and not waiting.carried
    assert waiting.message() == 'odometry restarted: carrying the pose over'
    assert stale(carry, 1.5, 2.0) == [None] * 10
    (result,) = fresh(carry, 2.0, 2.05, odom=Pose2D())
    assert result.carried and result.gap.sec == pytest.approx(1.05)
    late = CarryOver()
    fresh(late, 0.0, 1.0)
    stale(late, 1.0, 1.5)
    assert late.on_restart(1.5, CFG).wait
    refused = [r for r in stale(late, 1.5, 6.6) if r is not None]
    assert [r.refusal for r in refused] == ['the odometry did not resume within 5 s']
    assert fresh(late, 6.6, 6.7, odom=Pose2D()) == [None, None]


def test_old_gaps_do_not_count():
    carry = CarryOver()
    fresh(carry, 0.0, 1.0)
    stale(carry, 1.0, 2.0)
    fresh(carry, 2.0, 8.0, odom=Pose2D())
    assert carry.on_restart(8.0, CFG).refusal == 'no odometry gap before the restart'
    assert carry.gaps  # kept for GAP_KEEP_SEC, too old for this restart
    fresh(carry, 8.0, 18.0, odom=Pose2D())
    assert carry.gaps == []


FAR = Pose2D(26.0, 0.5, 0.3)  # odom->base of the old odometry, far from its origin


def stall_then_restart(carry) -> None:
    """A 0.7 s link stall of the old odometry, 0.8 s of it again, then the driver goes silent."""
    fresh(carry, 0.0, 1.0, odom=FAR)
    stale(carry, 1.0, 1.7)  # closes at 1.7: both ends are the old odometry
    fresh(carry, 1.7, 2.5, odom=FAR)
    stale(carry, 2.5, 5.0)  # the driver restarts


def test_a_restart_in_its_own_gap_waits_for_it_not_for_an_older_stall():
    """odometry/restarted comes before the tick that closes the restart's gap: it waits."""
    carry = CarryOver()
    stall_then_restart(carry)
    assert carry.on_restart(5.0, CFG).wait
    (result,) = fresh(carry, 5.0, 5.05, odom=Pose2D())
    assert result.carried and result.gap.after == Pose2D()  # the new odometry
    assert result.gap.before.odom_base == FAR and result.gap.sec == pytest.approx(2.55)


def test_the_restart_takes_the_gap_that_just_closed_not_an_older_stall():
    carry = CarryOver()
    stall_then_restart(carry)
    fresh(carry, 5.0, 5.1, odom=Pose2D())  # the tick closed the gap before the restart came
    result = carry.on_restart(5.1, CFG)
    assert result.carried and result.gap.after == Pose2D() and result.gap.t == pytest.approx(5.0)


def test_a_restart_without_a_gap_just_before_it_resets():
    """A jump, or a restart long after a stall: the stall's ends are both the old odometry."""

    def stalled(until: float) -> CarryOver:
        carry = CarryOver()
        fresh(carry, 0.0, 1.0, odom=FAR)
        stale(carry, 1.0, 1.7)
        fresh(carry, 1.7, until, odom=FAR)
        return carry

    assert stalled(3.0).on_restart(3.0, CFG).refusal == NO_GAP  # closed 1.3 s before
    assert stalled(2.6).on_restart(2.6, CFG).carried  # 0.9 s before: taken as the restart's


def test_two_gaps_around_the_restart_reset():
    carry = CarryOver()
    fresh(carry, 0.0, 1.0)
    stale(carry, 1.0, 1.7)
    fresh(carry, 1.7, 1.9, odom=Pose2D())
    stale(carry, 1.9, 2.5)  # silent again before the restart came
    assert carry.on_restart(2.5, CFG).refusal == AMBIGUOUS
    fresh(carry, 2.5, 2.6, odom=Pose2D())
    assert carry.on_restart(2.6, CFG).refusal == AMBIGUOUS  # two closed within a second


@pytest.mark.parametrize('word', MOVING_WORDS)
def test_no_carry_while_the_robots_charge_task_may_move_it(word):
    """docking, undocking, error: the vendor's program moves the robot while the driver is away."""
    why = f"charge_state {word} at the restart: the robot's charge task moves it"
    carry = CarryOver()
    fresh(carry, 0.0, 1.0, word=word)
    stale(carry, 1.0, 2.0)
    fresh(carry, 2.0, 2.1, odom=Pose2D(), word='idle')
    assert carry.on_restart(2.1, CFG, 'idle').refusal == why  # the word before the gap
    late = CarryOver()
    fresh(late, 0.0, 1.0, word='idle')
    stale(late, 1.0, 2.0)
    assert late.on_restart(2.0, CFG, word).wait
    (result,) = fresh(late, 2.0, 2.05, odom=Pose2D(), word=word)
    assert result.refusal == why  # the word when it is decided


@pytest.mark.parametrize('word', [None, 'idle', 'charging', 'line_charging'])
def test_a_robot_at_rest_or_charging_is_carried(word):
    carry = CarryOver()
    fresh(carry, 0.0, 1.0, word=word)
    stale(carry, 1.0, 2.0)
    fresh(carry, 2.0, 2.1, odom=Pose2D(), word=word)
    assert carry.on_restart(2.1, CFG, word).carried
