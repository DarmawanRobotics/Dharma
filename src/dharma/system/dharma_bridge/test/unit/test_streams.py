"""Streams: frame counter, segment ASDUs, the route JSON and the stream selection."""

from __future__ import annotations

import json
import math

import pytest

from dharma_bridge.core.elements import join_segments, parse_segment
from dharma_bridge.core.streams import (
    MIN_FPS,
    FrameCounter,
    Wants,
    next_due,
    route_payload,
    selection,
    stream_asdus,
)
from dharma_bridge.core.types import Cause, TypeId

CAMERAS = ('front', 'rear', 'left', 'right')


def test_frame_counter_wraps():
    frames = FrameCounter(start=2**32 - 1)
    assert frames.next() == 0
    assert frames.next() == 1


def test_stream_asdus_carry_one_frame():
    payload = bytes(3000)
    asdus = stream_asdus(TypeId.M_RP_NA_1, 4, payload, Cause.REQUEST)
    assert {a.type for a in asdus} == {TypeId.M_RP_NA_1}
    assert {a.cause for a in asdus} == {Cause.REQUEST}
    assert join_segments([parse_segment(a.element) for a in asdus]) == payload


def test_route_payload():
    data = route_payload([(1.23456, 2.0, 0.0), (3.0, 4.0, 5.0)], 600)
    assert json.loads(data) == {'t': 'route', 'points': [[1.235, 2.0, 0.0], [3.0, 4.0, 5.0]]}


def test_route_payload_thins_but_keeps_stops_and_ends():
    points = [(float(i), 0.0, 3.0 if i == 501 else 0.0) for i in range(1000)]
    kept = json.loads(route_payload(points, 100))['points']
    assert len(kept) <= 100
    assert kept[0][0] == 0.0 and kept[-1][0] == 999.0
    assert [501.0, 0.0, 3.0] in kept


def test_empty_route():
    assert json.loads(route_payload([], 600)) == {'t': 'route', 'points': []}


def test_a_new_session_wants_nothing_until_it_asks():
    assert selection({}, CAMERAS, 10.0) == Wants(fps=10.0, camera_name='front')
    assert selection(None, CAMERAS, 10.0) == Wants(fps=10.0, camera_name='front')


def test_the_apps_session_open():
    streams = {'camera': True, 'lidar': True, 'video': False, 'camera_fps': 8}
    assert selection(streams, CAMERAS, 10.0) == Wants(True, True, False, 8.0, 'front')


def test_the_apps_stream_selection_on_top_of_the_last():
    before = Wants(True, True, False, 8.0, 'front')
    chosen = {'camera': False, 'lidar': True, 'video': True, 'camera_fps': 8.0}
    chosen['camera_name'] = 'rear'
    assert selection(chosen, CAMERAS, 10.0, before) == Wants(False, True, True, 8.0, 'rear')
    assert selection({'lidar': False}, CAMERAS, 10.0, before) == Wants(
        True, False, False, 8.0, 'front'
    )


def test_the_map_and_the_field_are_switched_like_the_lidar():
    wants = selection({'map': True, 'field': True}, CAMERAS, 10.0)
    assert wants.map and wants.field and not wants.lidar
    wants = selection({'field': False, 'map': 'yes'}, CAMERAS, 10.0, wants)
    assert wants.map and not wants.field


@pytest.mark.parametrize(
    'body',
    [
        {'camera': 'yes', 'lidar': 1, 'video': None},
        {'camera_fps': True},
        {'camera_fps': '8'},
        {'camera_fps': math.nan},
        {'camera_fps': math.inf},
        {'camera_fps': 10**400},  # beyond any float
        {'camera_fps': 0},
        {'camera_fps': -5.0},
        {'camera_name': 5},
        {'camera_name': None},
        'camera',
        [True],
    ],
)
def test_wrong_types_are_ignored(body):
    before = Wants(True, True, False, 4.0, 'left')
    assert selection(body, CAMERAS, 10.0, before) == before


def test_fps_is_kept_between_the_minimum_and_the_maximum():
    assert selection({'camera_fps': 60}, CAMERAS, 10.0).fps == 10.0
    assert selection({'camera_fps': 2.5}, CAMERAS, 10.0).fps == 2.5
    assert selection({'camera_fps': 0.01}, CAMERAS, 10.0).fps == MIN_FPS
    assert selection({'camera_fps': 1e-300}, CAMERAS, MIN_FPS).fps == MIN_FPS


def test_an_unknown_camera_is_the_default_one():
    before = Wants(True, False, False, 8.0, 'rear')
    assert selection({'camera_name': 'thermal'}, CAMERAS, 10.0, before).camera_name == 'front'
    assert selection({'camera_name': ''}, CAMERAS, 10.0, before).camera_name == 'front'
    assert selection({'camera_name': 'thermal'}, (), 10.0).camera_name == ''


def test_pacing_keeps_the_beat_through_late_ticks():
    due, sent = -math.inf, []
    for now in (0.0, 0.125, 0.25, 0.4375, 0.5625, 0.625, 0.75, 1.0, 1.125):
        if now >= due:
            sent.append(now)
            due = next_due(due, now, 0.25)
    assert sent == [0.0, 0.25, 0.5625, 0.75, 1.0]  # 0.5625 late, 0.75 still on the beat


def test_pacing_after_a_pause_waits_an_interval():
    assert next_due(-math.inf, 5.0, 0.25) == 5.25
    assert next_due(1.0, 5.0, 0.25) == 5.25
    assert next_due(4.75, 5.0, 0.5) == 5.25
