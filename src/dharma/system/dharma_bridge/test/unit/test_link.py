"""Link: handshakes, waiting channels, taking the session, busy, password, station, timeouts."""

from __future__ import annotations

import pytest

from dharma_bridge.core.asdu import Asdu
from dharma_bridge.core.elements import decode_json, encode_time
from dharma_bridge.core.handheld import Handheld
from dharma_bridge.core.link import Ended, Link, Message, Opened, Refused
from dharma_bridge.core.types import NEGATIVE, TOS_BULK, Cause, Reject, TypeId

KEY = bytes.fromhex('5c1e0b1f6d0a4c27a3f1e98d2b74c6509e8f7a6b5c4d3e2f1a0b9c8d7e6f5a4b')
PAD = ('192.0.2.7', 40000)
OTHER = ('192.0.2.8', 40000)


@pytest.fixture
def link() -> Link:
    return Link(KEY, 'secret')


def handshake(link: Link, pad: Handheld, now: float = 0.0) -> bool:
    link.receive(pad.startdt(), pad.address, now)
    replies = link.take()
    return bool(replies) and pad.accept(replies[-1][0])


def connect(link: Link, address=PAD, now: float = 0.0, name: str = 'pad') -> Handheld:
    pad = Handheld(KEY, address)
    assert handshake(link, pad, now)
    events = link.receive(pad.session_open('secret', name), address, now)
    assert events == [Opened(name, {}, True)]
    return pad


def answers(link: Link, pad: Handheld) -> list:
    return [pad.open(data) for data, address, _ in link.take() if address == pad.address]


def test_constructor_needs_key_and_password():
    with pytest.raises(ValueError, match='password'):
        Link(KEY, '')
    with pytest.raises(ValueError, match='32 bytes'):
        Link(KEY[:31], 'secret')


def test_another_key_is_rejected_with_the_vector_bytes(vectors):
    """Check 3: a robot with another key answers the vectors' request with startdt_rej."""
    link = Link(bytes(32), 'secret')
    events = link.receive(bytes.fromhex(vectors['startdt_act']), PAD, 0.0)
    assert link.take() == [(bytes.fromhex(vectors['startdt_rej']), PAD, None)]
    assert events == [Refused(PAD, 'key')]
    assert not link.waiting


def test_robot_answers_the_vector_request(vectors):
    link = Link(KEY, 'secret', random=lambda: bytes.fromhex(vectors['robot_ephemeral']))
    link.receive(bytes.fromhex(vectors['startdt_act']), PAD, 0.0)
    assert link.take() == [(bytes.fromhex(vectors['startdt_con']), PAD, None)]


def test_other_version_is_rejected(link):
    pad = Handheld(KEY, PAD)
    link.receive(pad.startdt(version=3), PAD, 0.0)
    ((reply, _, _),) = link.take()
    assert len(reply) == 17 and reply[3] == 0x0F and reply[-1] == Reject.VERSION


def test_same_request_gets_the_same_answer_without_a_new_agreement():
    calls = []
    link = Link(KEY, 'secret', random=lambda: calls.append(1) or bytes([7]) * 32)
    pad = Handheld(KEY, PAD)
    request = pad.startdt()
    link.receive(request, PAD, 0.0)
    link.receive(request, PAD, 0.3)
    first, second = link.take()
    assert first == second and len(calls) == 1


def test_waiting_channel_takes_only_the_session_open(link):
    pad = Handheld(KEY, PAD)
    assert handshake(link, pad)
    early = pad.joystick(0.5, 0.0, 0.0)
    assert link.receive(early, PAD, 0.1) == []
    assert link.receive(pad.session_open('secret'), PAD, 0.2) == [Opened('pad', {}, True)]
    assert link.receive(early, PAD, 0.2) == []  # its counter was consumed


def test_wrong_password_is_denied_and_the_channel_dropped(link):
    pad = Handheld(KEY, PAD)
    assert handshake(link, pad)
    events = link.receive(pad.session_open('guess'), PAD, 0.1)
    assert events == [Refused(PAD, 'denied')]
    (asdu,) = answers(link, pad)
    assert (asdu.type, asdu.cause) == (TypeId.C_SO_NA_1, Cause.ACTIVATION_CON | NEGATIVE)
    assert decode_json(asdu.element) == {'reason': 'denied'}
    assert link.receive(pad.session_open('secret'), PAD, 0.2) == []
    assert link.live is None and not link.waiting


@pytest.mark.parametrize('password', [None, 42, ['secret']])
def test_password_that_is_no_text_is_denied(link, password):
    from dharma_bridge.core.elements import encode_json

    pad = Handheld(KEY, PAD)
    assert handshake(link, pad)
    body = encode_json({'name': 'pad', 'k': password})
    assert link.receive(pad.say(TypeId.C_SO_NA_1, body), PAD, 0.1) == [Refused(PAD, 'denied')]


def test_session_open_again_on_the_live_channel(link):
    pad = connect(link)
    assert link.receive(pad.session_open('secret', streams={'lidar': True}), PAD, 0.5) == [
        Opened('pad', {'lidar': True}, False)
    ]


def test_another_address_is_busy_while_the_driver_is_heard(link):
    connect(link)
    other = Handheld(KEY, OTHER)
    assert handshake(link, other, 1.0)
    assert link.receive(other.session_open('secret', 'tablet'), OTHER, 1.0) == [
        Refused(OTHER, 'busy')
    ]
    (asdu,) = answers(link, other)
    assert asdu.negative and decode_json(asdu.element) == {'reason': 'busy', 'msg': 'pad'}
    assert link.live.name == 'pad'


def test_same_ip_new_port_replaces_its_session(link):
    connect(link)
    again = Handheld(KEY, ('192.0.2.7', 40001))
    assert handshake(link, again, 1.0)
    events = link.receive(again.session_open('secret'), again.address, 1.0)
    assert events == [Ended('pad', 'replaced'), Opened('pad', {}, True)]
    assert link.live.address == again.address


def test_messages_of_the_live_session(link):
    pad = connect(link)
    events = link.receive(pad.joystick(0.1, 0.0, 0.0), PAD, 0.5)
    assert len(events) == 1 and isinstance(events[0], Message)
    assert events[0].asdu.type == TypeId.C_JS_NA_1 and events[0].counter == 1
    assert link.live.heard == 0.5


def test_datagram_from_another_address_is_dropped(link):
    pad = connect(link)
    assert link.receive(pad.joystick(0.1, 0.0, 0.0), OTHER, 0.5) == []


def test_foreign_station_is_dropped_and_does_not_keep_alive(link):
    pad = connect(link)
    foreign = pad.say(TypeId.C_TS_NA_1, encode_time(1), station=7)
    assert link.receive(foreign, PAD, 2.0) == [Refused(PAD, 'station')]
    assert link.live.heard == 0.0
    assert link.tick(3.01) == [Ended('pad', 'timeout')]


def test_own_station_is_taken(link):
    pad = connect(link)
    events = link.receive(pad.say(TypeId.C_TS_NA_1, encode_time(1), station=1), PAD, 0.1)
    assert len(events) == 1


def test_only_activations_are_taken(link):
    pad = connect(link)
    sealed = pad.channel.seal(
        Asdu(TypeId.C_TS_NA_1, Cause.ACTIVATION_CON, ((0, bytes(8)),)).encode()
    )
    assert link.receive(sealed, PAD, 0.1) == []


def test_session_times_out_after_three_seconds(link):
    connect(link)
    assert link.tick(2.9) == []
    assert link.tick(3.01) == [Ended('pad', 'timeout')]
    assert link.live is None


def test_a_handshake_after_a_silent_session_reports_its_timeout(link):
    """The handshake expires the silent session: its end must reach the node (zero, reset)."""
    connect(link)
    other = Handheld(KEY, OTHER)
    assert link.receive(other.startdt(), OTHER, 3.01) == [Ended('pad', 'timeout')]
    assert link.live is None
    assert link.tick(3.02) == []  # reported once


def test_stopdt_ends_the_session(link):
    pad = connect(link)
    assert link.receive(pad.stop(), PAD, 0.5) == [Ended('pad', 'stop')]
    assert link.live is None


def test_end_with_notice_sends_a_stopdt(link):
    pad = connect(link)
    link.take()
    assert link.end('shutdown', notify=True) == [Ended('pad', 'shutdown')]
    ((data, address, _),) = link.take()
    assert address == PAD and pad.open(data) == 'stop'


def test_send_seals_on_the_live_session(link):
    pad = connect(link)
    assert link.send(Asdu(TypeId.M_RS_NA_1, Cause.PERIODIC, ((0, b'{}'),)))
    (asdu,) = answers(link, pad)
    assert asdu.type == TypeId.M_RS_NA_1
    link.end('stop')


@pytest.mark.parametrize(
    ('kind', 'tos'),
    [
        (TypeId.M_CF_NA_1, TOS_BULK),  # camera, lidar and route segments: best effort
        (TypeId.M_LS_NA_1, TOS_BULK),
        (TypeId.M_RP_NA_1, TOS_BULK),
        (TypeId.M_LM_NA_1, TOS_BULK),  # the lidar map and the field view too
        (TypeId.M_FV_NA_1, TOS_BULK),
        (TypeId.M_RS_NA_1, None),  # None: the socket's EF, like every answer and U-frame
        (TypeId.C_NC_NA_1, None),
        (TypeId.C_TS_NA_1, None),
    ],
)
def test_take_marks_only_the_stream_segments_best_effort(link, kind, tos):
    pad = connect(link)
    assert all(mark is None for _, _, mark in link.take())  # the handshake's answers
    link.send(Asdu(kind, Cause.SPONTANEOUS, ((0, b'{}'),)))
    ((data, address, mark),) = link.take()
    assert address == PAD and mark == tos and pad.open(data).type == kind
    link.end('stop', notify=True)
    assert [mark for _, _, mark in link.take()] == [None]  # the STOPDT
    assert not link.send(Asdu(TypeId.M_RS_NA_1, Cause.PERIODIC, ((0, b'{}'),)))


def test_at_most_eight_waiting_channels_oldest_evicted(link):
    pads = [Handheld(KEY, (f'192.0.2.{10 + i}', 40000)) for i in range(9)]
    for i, pad in enumerate(pads):
        assert handshake(link, pad, i * 0.01)
    assert len(link.waiting) == 8
    assert link.receive(pads[0].session_open('secret'), pads[0].address, 0.2) == []
    assert link.receive(pads[8].session_open('secret'), pads[8].address, 0.2) != []


def test_waiting_channel_expires_after_ten_seconds(link):
    pad = Handheld(KEY, PAD)
    assert handshake(link, pad, 0.0)
    link.tick(10.01)
    assert link.receive(pad.session_open('secret'), PAD, 10.01) == []


def test_new_handshakes_of_one_ip_are_rate_limited(link):
    first, second = Handheld(KEY, PAD), Handheld(KEY, ('192.0.2.7', 40001))
    assert handshake(link, first, 0.0)
    assert not handshake(link, second, 0.05)  # dropped without an answer
    assert handshake(link, second, 0.3)


def test_reordered_apdu_inside_the_grace_is_taken(link):
    pad = connect(link)
    one, two = pad.test(1), pad.test(2)
    assert link.receive(two, PAD, 1.0)
    assert link.receive(one, PAD, 1.2)


def test_held_back_apdu_after_the_grace_is_dropped(link):
    pad = connect(link)
    one, two = pad.test(1), pad.test(2)
    assert link.receive(two, PAD, 1.0)
    assert link.receive(one, PAD, 1.3) == []


def test_grace_counts_from_the_first_higher_counter(link):
    pad = connect(link)
    one, two, three = pad.test(1), pad.test(2), pad.test(3)
    assert link.receive(two, PAD, 1.0)
    assert link.receive(three, PAD, 1.2)
    assert link.receive(one, PAD, 1.3) == []  # two arrived 0.3 s ago
