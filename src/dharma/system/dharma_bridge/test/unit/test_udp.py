"""The socket: EF by default, best effort per datagram."""

from __future__ import annotations

import socket

import pytest

from dharma_bridge.core.types import TOS_BULK, TOS_EF
from dharma_bridge.utils.udp import Udp

IP_RECVTOS = getattr(socket, 'IP_RECVTOS', 13)  # Python 3.10 and older lack the constant


@pytest.fixture
def udp():
    made = Udp('127.0.0.1', 0)
    yield made
    made.close()


@pytest.fixture
def peer():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', 0))
    sock.setsockopt(socket.IPPROTO_IP, IP_RECVTOS, 1)
    sock.settimeout(1.0)
    yield sock
    sock.close()


def received_tos(peer) -> int:
    data, control, _, _ = peer.recvmsg(2048, socket.CMSG_SPACE(4))
    assert data == b'x'
    ((level, kind, value),) = control
    assert (level, kind) == (socket.IPPROTO_IP, socket.IP_TOS)
    return value[0]


@pytest.mark.parametrize(('tos', 'seen'), [(None, TOS_EF), (TOS_BULK, TOS_BULK), (0x20, 0x20)])
def test_each_datagram_leaves_with_its_tos(udp, peer, tos, seen):
    assert udp.send(b'x', peer.getsockname(), tos)
    assert received_tos(peer) == seen


def test_a_refused_send_is_false(udp):
    assert not udp.send(b'x', ('255.255.255.255', 9))  # broadcast is not allowed
    assert not udp.send(b'x', ('255.255.255.255', 9), TOS_BULK)
