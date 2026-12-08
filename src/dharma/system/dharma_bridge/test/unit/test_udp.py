"""The socket: EF by default, best effort per datagram, kernel receive stamps, wait and wake."""

from __future__ import annotations

import socket
import threading
import time

import pytest

from dharma_bridge.core.types import TOS_BULK, TOS_EF
from dharma_bridge.utils.udp import SO_TIMESTAMPNS, TIMESPEC, Udp, kernel_stamp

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


def test_datagrams_carry_the_kernel_receive_time(udp, peer):
    before = time.time_ns()
    for n in range(3):
        peer.sendto(bytes([n]), ('127.0.0.1', udp.port))
    assert udp.wait(1.0)
    time.sleep(0.01)
    got = udp.receive()
    assert [data for data, _, _ in got] == [b'\x00', b'\x01', b'\x02']
    assert all(address == peer.getsockname() for _, address, _ in got)
    stamps = [stamp for _, _, stamp in got]
    assert before <= stamps[0] <= stamps[1] <= stamps[2] <= time.time_ns()
    assert udp.receive() == []


def test_kernel_stamp_reads_the_timespec():
    timespec = TIMESPEC.pack(1700000000, 123456789)
    assert kernel_stamp([(socket.SOL_SOCKET, SO_TIMESTAMPNS, timespec)]) == 1700000000123456789
    assert kernel_stamp([]) is None
    assert kernel_stamp([(socket.SOL_SOCKET, SO_TIMESTAMPNS, timespec[:8])]) is None
    assert kernel_stamp([(socket.IPPROTO_IP, socket.IP_TOS, b'\xb8')]) is None


def test_wait_returns_on_a_datagram_or_the_timeout(udp, peer):
    start = time.monotonic()
    assert not udp.wait(0.05)
    assert time.monotonic() - start >= 0.04
    peer.sendto(b'x', ('127.0.0.1', udp.port))
    assert udp.wait(1.0)
    assert udp.wait(0.0), 'the datagram waits until it is read'
    udp.receive()
    assert not udp.wait(0.0)


def test_wake_ends_the_wait_of_another_thread(udp):
    results = []
    waiter = threading.Thread(target=lambda: results.append(udp.wait(5.0)))
    start = time.monotonic()
    waiter.start()
    time.sleep(0.05)
    udp.wake()
    waiter.join(2.0)
    assert results == [False] and time.monotonic() - start < 1.0
    assert not udp.wait(0.0), 'the wake is used up'


def test_wait_on_a_closed_socket_is_an_error():
    udp = Udp('127.0.0.1', 0)
    udp.close()
    with pytest.raises(OSError):
        udp.wait(0.1)
