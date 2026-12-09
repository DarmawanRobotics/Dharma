"""The pose kept over a short odometry restart (dock.enabled, mode topic), or reset with why."""

from __future__ import annotations

import time

import pytest

rclpy = pytest.importorskip('rclpy')

from dock_rig import DOCKED, rigs  # noqa: E402
from std_msgs.msg import Empty  # noqa: E402

from dharma_interfaces.msg import LocalizationStatus  # noqa: E402
from dharma_localization.core.carry import RESTART_ERROR  # noqa: E402
from dharma_utils.math import Pose2D  # noqa: E402
from dharma_utils.testing import wait_for  # noqa: E402


@pytest.fixture
def rig(request, tmp_path):
    """Start rigs for this test."""
    with rigs(request.node.name, tmp_path) as make:
        yield make


def restart_driver(r, silent: float):
    """Silence the odometry, start it over at the identity, then send odometry/restarted."""
    r.driver.silent = True
    time.sleep(silent)
    r.driver.restart()
    carry = r.node.dock.carry
    assert wait_for(lambda: carry.open is None and resumed(r), 3.0)
    r.restarts.publish(Empty())


def resumed(r) -> bool:
    odom_base = r.node.odom_base()
    return odom_base is not None and odom_base.distance(Pose2D()) < 1e-9


def test_a_short_restart_keeps_the_pose_until_it_docks(rig):
    r = rig(pose=DOCKED)
    assert r.wait_source('dock')
    r.driver.say('idle')
    assert wait_for(lambda: r.node.dock.pile.episode is None, 3.0)
    before = r.base()
    restart_driver(r, 1.0)
    assert r.wait_source('carried_over')
    assert r.base().distance(before) < 0.01  # continuous on the new odometry
    assert r.node.localizer.estimator.map_odom.distance(Pose2D()) > 1.0
    assert wait_for(lambda: r.message().endswith('): dock to re-anchor'), 3.0)
    assert r.message().startswith('pose carried over an odometry restart (gap ')
    (warning,) = r.records.find('pose carried over an odometry restart')
    assert 0.5 <= warning.fields['gap_sec'] <= 1.2 and warning.fields['speed'] < 0.05
    assert r.records.find('carried_over') and not r.records.find(RESTART_ERROR)
    r.driver.say('charging')
    assert r.wait_source('dock') and r.at(DOCKED)


@pytest.mark.parametrize('case', ['gap', 'moving', 'not_localized'])
def test_a_restart_that_cannot_carry_resets_with_the_reason(rig, case):
    params = {'dock__carry_max_gap_sec': 0.6} if case == 'gap' else {}
    r = rig(word='idle', pose=DOCKED, **params)
    assert wait_for(lambda: r.message().startswith('not localized: lab has a docked pose'), 5.0)
    if case != 'not_localized':
        r.estimate(DOCKED)
        assert r.wait_source('pose_estimate')
    if case == 'moving':
        r.driver.speed = 1.0
        time.sleep(0.8)
    restart_driver(r, 1.45 if case == 'gap' else 1.0)
    why = {
        'gap': 'is longer than dock.carry_max_gap_sec (0.6 s)',
        'moving': 'm/s at the restart',
        'not_localized': 'not localized before the restart',
    }[case]
    assert wait_for(lambda: r.records.find(RESTART_ERROR), 3.0)
    reason = r.records.find(RESTART_ERROR)[0].fields['not_carried']
    assert why in reason and (case != 'moving' or reason.startswith('moving 1.0'))
    assert wait_for(lambda: r.status.last.state == LocalizationStatus.NONE, 3.0)
    assert wait_for(lambda: f'(not carried over: {reason})' in r.message(), 3.0)
    assert r.message().startswith('odometry restarted: localize again')
    assert r.source() == '' and not r.records.find('carried_over')


def localized_off_the_pile(rig, word='idle'):
    """Localized on the pile from its docked pose, then the word changes: the stay ends."""
    r = rig(pose=DOCKED)
    assert r.wait_source('dock')
    r.driver.say(word)
    assert wait_for(lambda: r.node.dock.pile.episode is None, 3.0)
    return r


def away(r, dx: float):
    """Shift the odometry dx ahead, then stand still past the speed window of the carry."""
    r.driver.move(dx)
    assert wait_for(lambda: r.node.localizer.estimator.odom_base.x > dx, 3.0)
    time.sleep(1.0)


def test_the_restart_before_its_gap_closes_carries_over_that_gap_not_an_older_stall(rig):
    """odometry/restarted with the first new odometry: a 1.2 s stall of the old one before it."""
    r = localized_off_the_pile(rig)
    away(r, 25.0)  # the old odometry far from its origin
    before = r.base()
    r.driver.silent = True  # a link stall: the old odometry resumes after it
    time.sleep(1.2)
    r.driver.silent = False
    time.sleep(1.5)
    r.driver.silent = True  # the driver restarts
    time.sleep(0.8)
    r.driver.restart()
    r.restarts.publish(Empty())  # as the monitor does, at the first new message
    assert r.wait_source('carried_over')
    assert wait_for(lambda: resumed(r), 3.0)
    assert r.base().distance(before) < 0.01, r.base()
    carried = 'pose carried over an odometry restart'  # logged just after the source changes
    assert wait_for(lambda: r.records.find(carried), 2.0)
    (warning,) = r.records.find(carried)
    assert 0.5 <= warning.fields['gap_sec'] <= 1.2


@pytest.mark.parametrize('word', ['docking', 'undocking'])
def test_no_carry_while_the_robots_charge_task_moves_it(rig, word):
    r = localized_off_the_pile(rig, word)
    restart_driver(r, 1.0)
    assert wait_for(lambda: r.records.find(RESTART_ERROR), 3.0)
    reason = r.records.find(RESTART_ERROR)[0].fields['not_carried']
    assert reason == f"charge_state {word} at the restart: the robot's charge task moves it"
    assert wait_for(lambda: r.status.last.state == LocalizationStatus.NONE, 3.0)
    assert r.source() == '' and not r.records.find('carried_over')


def test_a_lagging_tf_buffer_does_not_carry_the_old_odometry(rig):
    """The carry reads each odometry message, not TF: a buffer behind still holds the old pose."""
    r = localized_off_the_pile(rig)
    away(r, 20.0)
    before, odometry = r.base(), r.node.odometry
    old, read = odometry.odom_base(), odometry.odom_base
    lag = {'until': float('inf')}

    def behind(stamp=None):  # the old odometry's last pose until the lag ends
        if stamp is None and time.monotonic() < lag['until'] and not odometry.problem():
            return old
        return read(stamp)

    odometry.odom_base = behind
    r.driver.silent = True
    time.sleep(1.0)
    lag['until'] = time.monotonic() + 0.5
    r.driver.restart()
    r.restarts.publish(Empty())
    assert r.wait_source('carried_over')
    assert wait_for(lambda: time.monotonic() > lag['until'] and resumed(r), 3.0)
    est = r.node.localizer.estimator  # it tracks the new odometry again (TF caught up)
    assert wait_for(lambda: est.odom_base.distance(Pose2D()) < 1e-9, 2.0)
    assert r.base().distance(before) < 0.01, r.base()


def test_a_carried_pose_far_off_is_re_anchored_on_the_pile(rig):
    """Walked back onto the pile while the driver was down: the dock fixes it, however far."""
    r = localized_off_the_pile(rig)
    away(r, 5.0)  # 5 m from the pile when the driver restarts
    restart_driver(r, 1.0)  # meanwhile the vendor's handheld walks it back onto its pile
    assert r.wait_source('carried_over')
    r.driver.say('charging')
    assert r.wait_source('dock') and r.at(DOCKED, 1e-6)
    assert wait_for(lambda: r.records.find('dock: large correction'), 2.0)  # logged after
    (warning,) = r.records.find('dock: large correction')
    assert warning.fields['correction_m'] == pytest.approx(5.0, abs=0.01)
    assert warning.fields['was'] == 'carried_over'
    assert not r.records.find('dock: correction refused')
