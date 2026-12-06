"""One slot per LiDAR: the sources from robot.sensors or input.*, every state, what blocks."""

from __future__ import annotations

from dataclasses import replace

import numpy as np
import pytest

from dharma_perception.core import slots
from dharma_perception.core.config import InputConfig, PerceptionConfig
from dharma_perception.core.filtering import Obstacles
from dharma_perception.core.memory import NearField
from dharma_perception.core.slots import Slot, Slots, Source, sources
from dharma_perception.core.stage import Filtered
from dharma_utils.math import Pose2D
from dharma_utils.robot import Lidar

CONFIG = PerceptionConfig()
FRONT = Lidar(topic='/front/points', frame='front_lidar', lowest_beam_deg=-15.0)
REAR = Lidar(topic='/rear/points', frame='rear_lidar', required=False)
VIEW = NearField(0.5, 0.1)


def usable(stamp: float = 10.0) -> Filtered:
    """A usable obstacle set taken at stamp."""
    return Filtered(Obstacles(np.zeros((1, 2)), np.ones(1)), stamp, Pose2D(), VIEW)


def front_slot(**kw) -> Slot:
    """A slot of the required front LiDAR, started at monotonic time 0."""
    return Slot(Source.described('front', replace(FRONT, **kw), 0.5), 0.0)


def test_sources_come_from_robot_sensors_first():
    """Described LiDARs win over input.*; each keeps its name, policy and lowest beam."""
    found = sources((('front', FRONT), ('rear', REAR)), CONFIG)
    assert [s.name for s in found] == ['front', 'rear']
    front = found[0]
    assert (front.topic, front.type, front.frame) == (
        '/front/points',
        'pointcloud2',
        'front_lidar',
    )
    assert front.required and not found[1].required
    assert front.lowest_beam_deg == -15.0
    assert front.max_age == CONFIG.input.max_age_sec == 0.5


def test_old_input_parameters_are_the_one_lidar_fallback():
    """No robot.sensors.lidars: one unnamed source from input.*, header frame and stamp trusted."""
    (livox,) = sources((), CONFIG)
    assert (livox.name, livox.type, livox.topic) == ('', 'livox_custom', 'livox/lidar')
    assert livox.lowest_beam_deg is None and livox.max_age is None
    config = replace(CONFIG, input=InputConfig(type='pointcloud2', pointcloud_topic='/cloud'))
    (cloud,) = sources((), config)
    assert (cloud.type, cloud.topic, cloud.frame) == ('pointcloud2', '/cloud', 'livox_frame')


def test_no_lidar_at_all_blocks_and_names_the_parameter():
    """Empty robot.sensors.lidars and input.type '': every sector BLOCKED, the list named."""
    config = replace(CONFIG, input=InputConfig(type=''))
    assert sources((), config) == []
    reason = Slots([], 0.0).blocked()
    assert 'robot.sensors.lidars' in reason


def test_frame_policies():
    """check rejects another header frame, override ignores it, the fallback trusts it."""
    check = Source.described('front', FRONT, 0.5)
    assert check.frame_of('front_lidar') == ('front_lidar', '')
    assert check.frame_of('') == ('front_lidar', '')
    _, problem = check.frame_of('rear_lidar')
    assert 'rear_lidar' in problem and 'front_lidar' in problem
    override = Source.described('front', replace(FRONT, frame_policy='override'), 0.5)
    assert override.frame_of('livox_frame') == ('front_lidar', '')
    (legacy,) = sources((), CONFIG)
    assert legacy.frame_of('other') == ('other', '')
    assert legacy.frame_of('') == ('livox_frame', '')


def test_stamp_rules():
    """header: too old is LATE, ahead is CLOCK; arrival takes the clock; the fallback trusts."""
    header = Source.described('front', FRONT, 0.5)
    assert header.stamp_of(99.8, 100.0) == (99.8, '', '')
    assert header.stamp_of(99.0, 100.0)[1] == slots.LATE
    assert header.stamp_of(100.2, 100.0)[1] == slots.CLOCK
    assert header.stamp_of(100.05, 100.0)[1] == ''
    arrival = Source.described('front', replace(FRONT, stamp='arrival'), 0.5)
    assert arrival.stamp_of(3.0, 100.0) == (100.0, '', '')
    (legacy,) = sources((), CONFIG)
    assert legacy.stamp_of(3.0, 100.0) == (3.0, '', '')


def test_slot_states():
    """WAITING, then OK, BLIND, NO_TF, MISSING after the timeout; UNAVAILABLE stays."""
    slot = front_slot()
    assert slot.state == slots.WAITING and not slot.usable
    slot.refresh(0.4, 0.5)
    assert slot.state == slots.WAITING
    slot.refresh(0.6, 0.5)
    assert slot.state == slots.MISSING
    slot.accept(usable(), 1.0)
    assert slot.state == slots.OK and slot.usable
    slot.accept(replace(usable(), reason='LiDAR blind: 3 points'), 1.1)
    assert slot.state == slots.BLIND and slot.filtered is None
    slot.accept(replace(usable(), reason='no roll/pitch of the base (odom -> base TF)'), 1.2)
    assert slot.state == slots.NO_TF
    for state in (slots.MALFORMED, slots.WRONG_FRAME, slots.LATE, slots.CLOCK, slots.NO_TF):
        slot.fail(state, 'why', 1.3)
        assert slot.state == state and not slot.usable
    slot.fail(slots.UNAVAILABLE, 'livox_ros_driver2 not installed', 1.4)
    slot.refresh(10.0, 0.5)
    assert slot.state == slots.UNAVAILABLE


def test_a_required_lidar_that_is_not_usable_blocks_with_its_name():
    """front MISSING: blocked, naming front and its state; rear (optional) never blocks."""
    group = Slots(sources((('front', FRONT), ('rear', REAR)), CONFIG), 0.0)
    group[1].accept(usable(), 0.1)
    group.refresh(0.7, 0.5)
    reason = group.blocked()
    assert 'front' in reason and slots.MISSING in reason and 'rear' not in reason
    group[0].accept(usable(), 0.7)
    group[1].fail(slots.NO_TF, 'no TF', 0.7)
    assert group.blocked() == ''
    assert [s.source.name for s in group.left_out()] == ['rear']
    assert len(group.sets(0.5)) == 1


def test_only_optional_lidars_none_usable_blocks():
    """Every LiDAR optional and none usable: nothing to see with, BLOCKED."""
    group = Slots(sources((('rear', REAR),), CONFIG), 0.0)
    assert 'no usable LiDAR' in group.blocked()


def test_sets_leave_out_an_optional_one_too_old_to_merge():
    """An optional set older than the newest by more than the gap is left out, a required not."""
    group = Slots(sources((('front', FRONT), ('rear', REAR)), CONFIG), 0.0)
    group[0].accept(usable(10.0), 0.1)
    group[1].accept(usable(9.0), 0.1)
    assert [s.stamp for s in group.sets(0.5)] == [10.0]
    group[1].accept(usable(9.8), 0.2)
    assert [s.stamp for s in group.sets(0.5)] == [10.0, 9.8]


def test_the_fallback_reason_is_the_detail_alone():
    """The one unnamed LiDAR of input.* blocks with the reason as before (no name, no state)."""
    group = Slots(sources((), CONFIG), 0.0)
    group[0].fail(slots.NO_TF, 'no TF base_link <- unknown', 0.1)
    assert group.blocked() == 'no TF base_link <- unknown'
    named = front_slot()
    named.fail(slots.NO_TF, 'no TF base_link <- front_lidar', 0.1)
    assert named.reason() == 'lidar front: NO_TF (no TF base_link <- front_lidar)'


def test_changed_reports_each_new_state_once():
    """A state change is reported once, so the node logs it once."""
    slot = front_slot()
    assert slot.take_change() is False
    slot.accept(usable(), 0.1)
    assert slot.take_change() is True and slot.take_change() is False
    slot.accept(usable(), 0.2)
    assert slot.take_change() is False


@pytest.mark.parametrize('kind', ['livox', 'livox_custom'])
def test_livox_is_the_old_name_of_livox_custom(kind):
    """input.type livox and a described type livox both select livox_custom."""
    assert Source.described('a', replace(FRONT, type=kind), 0.5).type == 'livox_custom'


def test_each_slot_has_a_diagnostic_level():
    """OK is ok; a required LiDAR not usable is an error, an optional one a warning."""
    group = Slots(sources((('front', FRONT), ('rear', REAR)), CONFIG), 0.0)
    assert [s.level() for s in group] == ['error', 'warn']  # both WAITING
    group[0].accept(usable(), 0.1)
    group[1].accept(usable(), 0.1)
    assert [s.level() for s in group] == ['ok', 'ok']
    group.refresh(5.0, 0.5)
    assert [s.level() for s in group] == ['error', 'warn']  # both MISSING
