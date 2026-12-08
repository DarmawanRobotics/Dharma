"""One non-blocking UDP socket: drained by a timer, answered from the same port, EF by default."""

from __future__ import annotations

import contextlib
import socket
import struct

from dharma_bridge.core.types import TOS_EF

MAX_DATAGRAM = 65535
MAX_BATCH = 256  # datagrams one drain reads at most
TOS = struct.Struct('i')  # an IP_TOS control message carries an int


class Udp:
    """A bound, non-blocking IPv4 datagram socket whose datagrams leave marked EF."""

    def __init__(self, address: str, port: int):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.sock.bind((address, port))
        with contextlib.suppress(OSError):  # unmarked where the system refuses
            self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_TOS, TOS_EF)

    @property
    def port(self) -> int:
        """The bound port."""
        return self.sock.getsockname()[1]

    def receive(self) -> list:
        """Return up to MAX_BATCH waiting (data, address) pairs."""
        out = []
        while len(out) < MAX_BATCH:
            try:
                out.append(self.sock.recvfrom(MAX_DATAGRAM))
            except OSError:  # nothing waiting, or an ICMP error of an earlier send
                break
        return out

    def send(self, data: bytes, address: tuple, tos: int | None = None) -> bool:
        """Send one datagram, marked tos (None: the socket's EF); False when refused."""
        try:
            if tos is None:
                self.sock.sendto(data, address)
            else:
                control = [(socket.IPPROTO_IP, socket.IP_TOS, TOS.pack(tos))]
                self.sock.sendmsg([data], control, 0, address)
        except OSError:
            return False
        return True

    def close(self):
        """Close the socket."""
        self.sock.close()
