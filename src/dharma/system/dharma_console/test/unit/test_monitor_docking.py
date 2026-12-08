"""The console's docking lines: the dock tag, or the charging point and the robot's word."""

from __future__ import annotations

import math
from types import SimpleNamespace

from dharma_console.core.monitor import status


class Docking(SimpleNamespace):
    IDLE, SEARCHING, DOCKED, GOING, PROGRAM = 0, 1, 8, 11, 13


def docking(**kw):
    values = {'state': Docking.GOING, 'mode': 'charging_point', 'tag_visible': False}
    values.update(tag_age=math.inf, remaining=2.5, lateral=0.1, yaw_error=math.radians(-12.0))
    values.update(charge_state='idle', message='going to the charging point: 2.5 m')
    values.update(kw)
    return Docking(**values)


def test_nothing_while_idle():
    assert status.docking(docking(state=Docking.IDLE)) == []


def test_charging_point_shows_the_distance_the_heading_and_the_robots_word():
    lines = status.docking(docking())
    assert lines[0].text == 'Docking: GOING'
    assert lines[1].text == 'charging point 2.50 m, yaw error -12.0 deg, charge_state idle'
    assert lines[2].text == 'going to the charging point: 2.5 m'
    lines = status.docking(docking(state=Docking.PROGRAM, charge_state=''))
    assert lines[1].text.endswith('charge_state unknown')


def test_tag_docking_shows_the_tag():
    lines = status.docking(docking(state=Docking.SEARCHING, mode='tag', message=''))
    texts = [line.text for line in lines]
    assert texts == ['Docking: SEARCHING', 'tag seen inf s ago, 2.50 m, lateral 0.10 m']
